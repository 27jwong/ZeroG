"""See-through standby: a sleeping comma 3 or 3X shows the piece of road it hides from the driver.

Distances are metres in the device frame (x forward, y right, z down) from the middle of the screen.
"""

from collections import deque
from dataclasses import replace
from functools import cache
import math
import time
from types import SimpleNamespace
from typing import Any, cast

import numpy as np

from openpilot.cereal import log, messaging
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.camera import view_frame_from_device_frame
from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.selfdrive.ui.onroad.cameraview import CameraView
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.starpilot.schema_cache import get_cache
from openpilot.starpilot.ui import standby_storage
from openpilot.starpilot.ui.display_preferences import SCREEN_OFF_MINUTES
from openpilot.starpilot.ui.feature_settings_state import FeatureRow
from openpilot.starpilot.ui.onroad import OnroadView
from openpilot.starpilot.ui.presentation import Profile
from openpilot.starpilot.ui.raylib import rl
from openpilot.starpilot.ui.render_target import modelview_scale
from openpilot.starpilot.ui.see_through_settings import DEFAULTS, DISTANCE_LIMITS, EYES, PARAM, SHIFT_LIMIT, SeeThroughOwner, read_settings, supported
from openpilot.system.ui.lib.application import FontWeight, MouseEvent, MousePos, TextAlignment, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.button import Button, ButtonStyle
from openpilot.system.ui.widgets.label import gui_label

# comma 3X, measured from photos of the device (about 2 mm)
SCREEN_SIZE = (0.137, 0.068)
WIDE_LENS = np.array([0.02, -0.0395, -0.0185])
CABIN_LENS = np.array([0.0, 0.0, 0.045])
WIDE_FOCAL = 605.0  # pixels per radian: a fisheye, fitted on recorded turns; DEVICE_CAMERAS' flat lens is degrees off out here
FACE_SCALE = np.array([1928, 1208]) / 598.0  # facePosition to slope, as in selfdrive/monitoring/policy.py
# Face readings jump about by themselves, on a sunny day 2-3 times more than on a dull one. So the picture drifts slowly after small
# changes, and follows the head at once when it is clearly off.
EASE, CALM = 0.005, 0.6  # seconds the picture takes to follow: when far off, and how much longer when nearly right
NEARLY_RIGHT = 0.0025  # slope, about 1.6 mm at the eyes
LOOK_AHEAD = 0.4  # share of the delay made up for while the head moves; more overshoots when it stops
MOVING = 0.11  # slope per second, about 7 cm/s, at which half of that applies
LONGEST_LOOK_AHEAD = 0.15  # seconds, a little more than a reading's usual age: a face lost in mid-move does not run on
# When the car rocks, the head stays behind for a moment. The gyro feels that at once; a face reading shows it over 0.1 s later. Fitted on
# five drives, where it accounts for a fifth of all quick head movement, and more of it on hard bumps.
SWAY = 0.7 * np.array([0.121, 0.042]) / FACE_SCALE  # facePosition per radian a second of rolling right and of nose up; all of it adds shake
SWAY_TIME = 0.12  # seconds of rocking that count
EYES_ABOVE_FACE = 0.035  # the tracked point is about the nose tip
HALF_EYE_SPACING = 0.0315
# Everything is drawn as if it stood this far ahead. Treating the lower part as flat road instead made poles and trees lean, by about
# 20 degrees at 30 mph, and lined recorded pictures up a little worse (typically 6.0 mm off instead of 4.8, at 7-45 mph).
SCENE_DISTANCE = 18.0  # metres, the best fit for those pictures
TYPICAL_FACE = (0.164, -0.049)  # a left-hand-drive driver, until a face has been seen
MAX_FRAME_AGE = 0.5  # seconds
MAX_SILENCE = 1.0  # seconds without selfdriveState
# Moving the picture on with the car suits what stands still but misplaces traffic keeping pace; by the upper speed it no longer helps.
SHIFT_FADE_SPEEDS = (22.0, 27.0)  # m/s
SHOWN_LATER = 0.035  # seconds from drawing to the middle of the picture's time on screen; a video from the driver's head says 30
PICTURE_TAKEN = 0.008  # seconds from a camera's start of frame to the lines that matter here, matched to the gyro
PICTURE_AGE = 0.07  # seconds, on average, from the camera taking a picture to the driver seeing it
CAMERA_PERIOD, CABIN_LATER = 0.05, 0.025  # seconds; camerad starts the cabin camera half a period after the wide one
FACE_FOUND = 0.038  # seconds from the cabin camera's start of frame to its face reading, at the least: on some drives 53 by turns
FACE_LATE = 0.022  # seconds before that start of frame that the head was where the reading puts it, matched to a video from the driver's head
MOST_FRAMES = 3  # drawn per UI cycle, so 60 a second: the cameras run at 20, but the newest picture is aimed anew for every screen frame
MOST_WORK = 0.5  # share of the UI's time that making pictures may take, or there are fewer: the CPU draws them
PICTURE_SIZE = (480, 240)  # drawn small and stretched: one camera pixel still covers about 4 of these
BEND_POINTS = (17, 9)  # spots across and down where the line of sight is worked out; straight lines between them are up to 0.05 pixels off
FULL_LIGHT = 70.0  # the camera's light reading is 96-100 by day
# The least of its brightness the picture keeps. The reading is already 0 on a lit street at night, where there is still plenty to see;
# on a dark road the picture is nearly black by itself.
NIGHT_BRIGHTNESS = 0.4

LUMA = np.array([0.299, 0.587, 0.114], dtype=np.float32)
# The wide camera shows grey road slightly green (on every drive checked), and the screen is far dimmer than daylight.
LESS_GREEN = np.array([0.0375, -0.019, 0.0], dtype=np.float32)
# How much brighter to show a pixel, by its brightest color: up to 3 times the light, without clipping or changing the hue.
BRIGHTER = ((3.0 / (1.0 + 2.0 * np.linspace(0.0, 1.0, 1025) ** 2.2)) ** (1 / 2.2)).astype(np.float32)


def like_outside(rgb: np.ndarray, light: float) -> np.ndarray:
  """The camera's colors as they should look on the screen, dimmed to that light."""
  rgb = rgb.astype(np.float32) / 255
  rgb = np.clip(rgb + np.minimum(rgb @ LUMA / 0.2, 1.0)[..., None] * LESS_GREEN, 0.0, 1.0)
  brightest = np.maximum(np.maximum(rgb[..., 0], rgb[..., 1]), rgb[..., 2])
  gain = BRIGHTER[np.rint(brightest * (len(BRIGHTER) - 1)).astype(np.intp)]
  return np.rint(255 * light * gain[..., None] * rgb).astype(np.uint8)


def _between(spots: int, points: int) -> np.ndarray:
  """Weights that fill in evenly spaced spots from fewer points, the first and last of which are on the edges."""
  place = (np.arange(spots) + 0.5) / spots * (points - 1)
  return np.maximum(1.0 - np.abs(place[:, None] - np.arange(points)), 0.0).astype(np.float32)


ACROSS, DOWN = (_between(spots, points) for spots, points in zip(PICTURE_SIZE, BEND_POINTS, strict=True))


def camera_pixels(rows: np.ndarray, width: int, height: int) -> tuple[np.ndarray, np.ndarray]:
  """Which pixels of the wide camera's picture, across and down, the eye sees at BEND_POINTS of the screen."""
  right, down = (np.linspace(0.0, 1.0, points) for points in BEND_POINTS)
  x, y, z = np.moveaxis(np.stack(np.broadcast_arrays(right, down[:, None], 1.0), axis=-1) @ np.asarray(rows).T, -1, 0)
  off_axis = np.maximum(np.hypot(x, y), 1e-6)
  scale = WIDE_FOCAL * np.arctan2(off_axis, z) / off_axis
  return width / 2 + scale * x - 0.5, height / 2 + scale * y - 0.5


def _blur(camera_pixel: float) -> np.ndarray:
  """Smooths over one camera pixel, which is that wide in the picture. With the linear bending before it, this makes a cubic B-spline."""
  reach = math.ceil(camera_pixel)
  weights = np.maximum(camera_pixel - np.abs(np.arange(-reach, reach + 1)), 0.0)
  return (weights / weights.sum()).astype(np.float32)


def draw_picture(frame, rows: np.ndarray, light: float) -> np.ndarray:
  """What the eye sees through the screen, PICTURE_SIZE in RGBA, from a wide camera frame and lines_of_sight()."""
  import cv2
  x, y = camera_pixels(rows, frame.width, frame.height)
  # Only the piece of the frame that shows, with a little around it. Chroma comes in pairs, so its edges are even.
  (left, right), (top, bottom) = ((int(np.clip(seen.min() - 1, 0, size - 8)) // 2 * 2, int(np.clip(seen.max() + 3, 8, size)) // 2 * 2)
                                  for seen, size in ((x, frame.width), (y, frame.height)))
  data = np.frombuffer(frame.data, dtype=np.uint8)
  luma = data[:frame.stride * frame.height].reshape(frame.height, frame.stride)[top:bottom, left:right]
  chroma = data[frame.uv_offset:frame.uv_offset + frame.stride * (frame.height // 2)].reshape(frame.height // 2, frame.stride // 2, 2)
  piece = like_outside(cv2.cvtColorTwoPlane(luma, chroma[top // 2:bottom // 2, left // 2:right // 2], cv2.COLOR_YUV2RGB_NV12), light)

  across, down = (DOWN @ (seen - start).astype(np.float32) @ ACROSS.T for seen, start in ((x, left), (y, top)))
  picture = cv2.remap(piece, across, down, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
  width, height = PICTURE_SIZE
  wide = width / np.hypot(x[:, -1] - x[:, 0], y[:, -1] - y[:, 0]).mean()
  tall = height / np.hypot(x[-1] - x[0], y[-1] - y[0]).mean()
  return cv2.cvtColor(cv2.sepFilter2D(picture, -1, _blur(wide), _blur(tall), borderType=cv2.BORDER_REPLICATE), cv2.COLOR_RGB2RGBA)


def eye_position(face, distance: float, eye: int) -> np.ndarray:
  """Where the driver's eye is, from driver monitoring's facePosition and the eyes-to-screen distance."""
  x, y = FACE_SCALE * face
  ray = np.array([-1.0, -x, y])  # the cabin camera looks backwards: its right is the car's left
  offset = CABIN_LENS + [0.0, eye * HALF_EYE_SPACING, -EYES_ABOVE_FACE]
  return offset + distance * ray / np.linalg.norm(ray)


def face_time(heard: float, wide_start: float) -> float:
  """When the head was where StarPilot's newest head position puts it, from when the UI heard of it and any start of a wide camera frame.

  The position comes without a time, and going by when it was heard makes a steady head movement look jumpy. The cameras keep time: it is
  from the last cabin picture that can have been read by then.
  """
  start = wide_start + CABIN_LATER
  return start + CAMERA_PERIOD * math.floor((heard - FACE_FOUND - start) / CAMERA_PERIOD) - FACE_LATE


def lines_of_sight(eye: np.ndarray, shift, wide_from_device_euler, road_euler, travel: float = 0.0, turned=(0.0, 0.0, 0.0)) -> np.ndarray:
  """Three rows, for draw_picture(): what the eye sees through each spot of the screen, as seen by the wide camera.

  The camera's picture is from before the car went `travel` metres and `turned` (radians: rolled right, nose up, to the right).
  """
  (width, height), (right, down) = SCREEN_SIZE, np.asarray(shift) / 1000
  ray_from_screen = np.array([[0.0, 0.0, 0.0], [width, 0.0, -width / 2 - right], [0.0, height, -height / 2 - down]])
  ray_from_screen[:, 2] -= eye
  forward = rot_from_euler(road_euler)[:, 0]
  closeness = forward @ ray_from_screen / SCENE_DISTANCE  # 1 / how many rays it takes to get there
  camera_from_device = view_frame_from_device_frame @ rot_from_euler(wide_from_device_euler)
  camera_from_now = camera_from_device @ rot_from_euler(turned)
  start = camera_from_now @ (eye + forward * travel) - camera_from_device @ WIDE_LENS
  return camera_from_now @ ray_from_screen + np.outer(start, closeness)


@cache
def saved_calibration():
  """The last drive's camera alignment, for use before calibration has been heard on this one."""
  saved = get_cache(ui_state.params, "CalibrationParams")
  return messaging.log_from_bytes(saved, log.Event).extrinsicsCalibration if saved else None


def camera_alignment() -> tuple[list[float], list[float]]:
  calibration = ui_state.sm["extrinsicsCalibration"]
  if len(calibration.wideFromDeviceEuler) != 3:
    calibration = saved_calibration()
  if calibration is None or len(calibration.wideFromDeviceEuler) != 3 or len(calibration.rpyCalib) != 3:
    return [0.0] * 3, [0.0] * 3
  return list(calibration.wideFromDeviceEuler), list(calibration.rpyCalib)


class WideWindow(CameraView):
  """Only keeps the newest wide camera frame; see draw_picture() for what is shown of it."""

  def __init__(self):
    super().__init__("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD)
    if not self._software_renderer:
      raise RuntimeError("See-Through Screen can only draw on a screen that the CPU draws")

  def _init_clients(self, name, stream_type):
    self._clients = {stream_type: VisionIpcClient(name, stream_type, conflate=True)}
    self.client = self._clients[stream_type]


class Turning:
  """How far the device has turned (rolled right, nose up, to the right), from its gyro."""

  def __init__(self):
    self._times: deque[float] = deque(maxlen=64)  # 0.6 s
    self._angles: deque[np.ndarray] = deque(maxlen=64)
    self._table: tuple[np.ndarray, np.ndarray] | None = None  # the same as arrays, until the next reading
    self._offset: np.ndarray | None = None  # what the gyro reads at rest

  def add(self, seconds: float, reading) -> None:
    rate = -np.asarray(reading, dtype=float)[::-1]  # as in locationd
    step = min(seconds - self._times[-1], 0.1) if self._times else 0.0
    self._angles.append((self._angles[-1] if self._angles else np.zeros(3)) + rate * step)
    self._times.append(seconds)
    self._table = None

  def correct(self, seconds: float, true_rate) -> None:
    """Learn the gyro's offset from locationd, which has already taken it out."""
    if len(self._times) > 8 and self._times[0] < seconds - 0.05:
      offset = self._raw(seconds - 0.05, seconds) / 0.05 - true_rate
      self._offset = offset if self._offset is None else self._offset + 0.02 * (offset - self._offset)

  def _raw(self, start: float, end: float) -> np.ndarray:
    if self._table is None:
      self._table = np.array(self._times), np.array(self._angles).T
    times, angles = self._table
    return np.array([np.interp(end, times, axis) - np.interp(start, times, axis) for axis in angles])

  def between(self, start: float, end: float) -> np.ndarray:
    """Radians turned; the end may be a little ahead of the last reading, which is taken to carry on."""
    if len(self._times) < 8 or not self._times[0] <= start or end - self._times[-1] > 0.15:
      return np.zeros(3)
    last = self._times[-1]
    turned = self._raw(start, end) + self._raw(self._times[-5], last) / (last - self._times[-5]) * max(end - last, 0.0)
    return turned - (0.0 if self._offset is None else self._offset * (end - start))


class Head:
  """Where to take the driver's face to be, in facePosition units: calm while it is nearly still, quick when it really moves."""

  def __init__(self):
    self._place = self.shown = np.array(TYPICAL_FACE)
    self._speed = np.zeros(2)
    self._seen = self._drawn = -np.inf

  def add(self, seconds: float, face) -> None:
    face, step = np.array(face), seconds - self._seen
    if step > 0.01:  # results that piled up can share a picture's time, which says nothing about speed
      self._speed = (face - self._place) / step if step < 0.3 else np.zeros(2)
    self._place, self._seen = face, seconds

  def at(self, seconds: float) -> np.ndarray:
    ahead = seconds - self._seen
    if ahead > 0.3:  # hidden: assumed to be where it was
      target = self._place
    else:
      square = np.sum((FACE_SCALE * self._speed) ** 2)
      target = self._place + self._speed * square / (square + MOVING ** 2) * LOOK_AHEAD * min(ahead, LONGEST_LOOK_AHEAD)
    step, off = min(seconds - self._drawn, 1.0), target - self.shown
    ease = EASE + CALM / (1.0 + (np.linalg.norm(FACE_SCALE * off) / NEARLY_RIGHT) ** 4)
    self.shown = self.shown + off * step / (ease + step)
    self._drawn = seconds
    return self.shown


class HeadRequest:
  """Takes the place of StarPilot's road view, to ask for the driver's head position without drawing the road.

  StarPilot gives the position only to a hook on its road view. This module's hook (extension/hooks.py) answers when it is this that is to
  be drawn. Other modules' cards on the road view stay out of the way of an alert, so this says that there is one. There is nothing else
  to draw here: without the hook, StarPilot's road view stops with an error on its first line.
  """

  fonts = SimpleNamespace(profile=Profile.LARGE)
  alert = SimpleNamespace(fading=True)
  border_signals = None

  def __init__(self):
    self.head_pose: tuple[float, float, float, float, float] | None = None  # right, down (as facePosition), pitch, yaw, roll

  def ask(self):
    self.head_pose = None
    cast(Any, OnroadView).render(self, self)
    return self.head_pose


class SeeThrough:
  """What a sleeping screen shows. The screen still counts as asleep, so waking it works as it always has."""

  def __init__(self):
    self._settings = DEFAULTS
    self._settings_time = -np.inf
    self._window: WideWindow | None = None
    self._frame_id = -1
    self._frame_time = -np.inf
    self._picture: np.ndarray | None = None
    self._gyro = None
    self._sm: messaging.SubMaster | None = None
    self._turning = Turning()
    self._head = Head()
    self._request = HeadRequest()
    self._asked_at = -1
    self._last_pose = None
    self.face_seen = False
    self._failed = False
    self._cycles = 0
    self._work = 0.0  # seconds a picture takes, lately

  def use(self, settings: dict) -> None:
    self._settings = settings
    self._settings_time = time.monotonic()

  def ready(self) -> bool:
    """Whether a sleeping screen has a live picture to show; it goes dark otherwise."""
    if time.monotonic() - self._settings_time > 1.0:
      self.use(read_settings())
    # selfdrived's silence is an emergency that only the awake screen can show; never cover it with a calm road.
    talking = time.monotonic() - ui_state.sm.recv_time["selfdriveState"] < MAX_SILENCE
    return self._settings["enabled"] and talking and self.poll()

  def poll(self) -> bool:
    if self._failed:
      return False
    try:
      if self._window is None:
        self._window = WideWindow()
      window = self._window
      if not window._poll_camera():
        return False
      if window.client.frame_id != self._frame_id:
        self._frame_id = window.client.frame_id
        self._frame_time = time.monotonic()
      return time.monotonic() - self._frame_time < MAX_FRAME_AGE
    except Exception:
      self._fail()
      return False

  def prepare(self, light: float = 1.0) -> bool:
    """Make the newest picture, ready for draw(). False when there is none."""
    if not self.poll():
      return False
    try:
      window = self._window
      frame = window.frame
      self._listen()
      self._look(window.client.timestamp_sof / 1e9)
      shown = time.clock_gettime(time.CLOCK_BOOTTIME) + SHOWN_LATER
      eye = eye_position(self._head.at(shown) + self._sway(shown), self._settings["distance"] / 100, self._settings["eye"])
      motion = self._motion(window.client.timestamp_sof / 1e9 + PICTURE_TAKEN, shown)
      rows = lines_of_sight(eye, self._settings["shift"], *camera_alignment(), *motion)
      self._picture = draw_picture(frame, rows, light)
      return True
    except Exception:
      self._fail()
      return False

  def draw(self, rect: rl.Rectangle) -> None:
    """Show the picture that prepare() has just made."""
    try:
      import cv2
      scale_x, scale_y = modelview_scale()  # StarPilot draws the 3X's screen smaller, and the display enlarges it
      width, height = round(rect.width * scale_x), round(rect.height * scale_y)
      pixels = cv2.resize(self._picture, (width, height), interpolation=cv2.INTER_LINEAR)  # several times faster than blit's own stretching
      rl.cpu.target_raylib()
      rl.cpu.blit(pixels, width, height, 4 * width, False, rl.Rectangle(0, 0, width, height), rect, rl.Vector2(0, 0), 0.0, rl.WHITE, False)
    except Exception:
      self._fail()

  def draw_asleep(self, width: int, height: int) -> bool:
    """One UI cycle of a sleeping screen, in several smooth frames. False when it is dark and nothing was drawn."""
    if not device.sleep_lit:
      return False
    began, working = time.monotonic(), 0.0
    frames = min(max(int(MOST_WORK / gui_app.target_fps / max(self._work, 1e-3)), 1), MOST_FRAMES)
    rl.set_target_fps(frames * gui_app.target_fps)
    for _ in range(frames):
      started = time.monotonic()
      # At night the camera brightens the road and the backlight stops at 30%, so dim the picture itself.
      live = self.prepare(min(max(ui_state.light_sensor / FULL_LIGHT, NIGHT_BRIGHTNESS), 1.0))
      rl.begin_drawing()
      rl.clear_background(rl.BLACK)
      if live:
        self.draw(rl.Rectangle(0, 0, width, height))
      working += time.monotonic() - started
      rl.end_drawing()  # waits for the screen
    rl.set_target_fps(gui_app.target_fps)
    self._work += 0.05 * (working / frames - self._work)
    self._cycles += 1
    if self._cycles % 600 == 0:  # about every 30 s; uiDebug says nothing while the screen is asleep
      cloudlog.debug(f"see-through drew {frames} frames in {1000 * (time.monotonic() - began):.0f} ms, working {1000 * self._work:.1f} ms on each")
    return True

  def _fail(self) -> None:
    # This runs on the driving UI's own thread: go dark for good rather than take the UI down.
    cloudlog.exception("see-through screen failed")
    self._failed = True

  def _motion(self, taken: float, shown: float) -> tuple[float, np.ndarray]:
    """How far to move the picture on, and how far the car turned, between the camera taking it and the driver seeing it.

    Turning moves everything alike, so it follows every screen frame. Travel does not, and SCENE_DISTANCE is only a guess: following it
    slid cars alongside, far scenery and drops on the windshield 13 mm sideways at 35 mph and snapped them back with each new picture.
    """
    sm = ui_state.sm
    speed = sm["carState"].vEgo if sm.alive["carState"] else 0.0
    return speed * PICTURE_AGE * np.interp(speed, SHIFT_FADE_SPEEDS, (1.0, 0.0)), self._turning.between(taken, shown)

  def _sway(self, seconds: float) -> np.ndarray:
    """How far the head is left behind by the car rocking under it, in facePosition units."""
    return SWAY * self._turning.between(seconds - SWAY_TIME, seconds)[:2] / SWAY_TIME

  def _listen(self) -> None:
    if self._sm is None:  # ui_state's is only read 20 times a second
      self._gyro, self._sm = messaging.sub_sock("gyroscope"), messaging.SubMaster(["deviceMotion"])
    for data in messaging.drain_sock_raw(self._gyro)[-64:]:
      reading = messaging.log_from_bytes(data, log.Event).gyroscope
      if reading.which() == "gyroUncalibrated":
        self._turning.add(reading.timestamp / 1e9, reading.gyroUncalibrated.v)
    sm = self._sm
    sm.update(0)
    if sm.updated["deviceMotion"] and sm["deviceMotion"].angularVelocityDevice.valid:
      rate = sm["deviceMotion"].angularVelocityDevice
      self._turning.correct(sm.logMonoTime["deviceMotion"] / 1e9 - 0.01, np.array([rate.x, rate.y, rate.z]))

  def _look(self, wide_start: float) -> None:
    if ui_state.sm.frame == self._asked_at:  # StarPilot has nothing newer until the next UI cycle
      return
    self._asked_at = ui_state.sm.frame
    pose = self._request.ask()
    self.face_seen = pose is not None
    if pose is not None and pose != self._last_pose:
      self._last_pose = pose
      heard_ago = time.monotonic() - max(ui_state.sm.recv_time.values())  # the UI does more between that and this
      seen = face_time(time.clock_gettime(time.CLOCK_BOOTTIME) - heard_ago, wide_start)
      self._head.add(seen, np.array(pose[:2]) - self._sway(seen))  # calmed without the sway, which is up to date by itself


see_through = SeeThrough()


BAR_HEIGHT = 190


def in_park() -> bool:
  """The car is on, for StarPilot gives no head position otherwise, and in Park. A red alert needs the driving screen even then."""
  sm = ui_state.sm
  car = sm["carState"]
  return (ui_state.started and sm.alive["carState"] and sm.valid["carState"] and car.standstill and str(car.gearShifter) == "park" and
          sm["selfdriveState"].alertStatus != log.SelfdriveState.AlertStatus.critical)


class SeeThroughSetup(Widget):
  """Page for in Park with the car on: the live see-through picture with its settings on top."""

  def __init__(self):
    super().__init__()
    self._settings, self._read_time = dict(DEFAULTS), 0.0
    self._switch = self._child(Button("", self._toggle, font_size=50))
    self._eye = self._child(Button(lambda: tr(EYES[self._settings["eye"]]), self._next_eye, font_size=50))
    self._closer = self._child(Button("-", lambda: self._move(-1)))
    self._farther = self._child(Button("+", lambda: self._move(1)))
    self._recenter = self._child(Button(lambda: tr("Re-center"), lambda: self._save(shift=DEFAULTS["shift"]), font_size=50))
    self._drag_from: MousePos | None = None
    self._live = False
    self._done = self._child(Button(lambda: tr("Done"), gui_app.pop_widget, button_style=ButtonStyle.PRIMARY))
    device.add_interactive_timeout_callback(self._close)

  def show_event(self):
    super().show_event()
    self._read()
    gui_app.add_render_prepare(self._prepare, self.hide_event)
    device.set_override_interactive_timeout(300)

  def hide_event(self):
    super().hide_event()
    gui_app.remove_render_prepare(self._prepare)
    device.set_override_interactive_timeout(None)

  def _close(self):
    if gui_app.get_active_widget() is self:
      gui_app.pop_widget()

  def _read(self):
    self._settings, self._read_time = read_settings(), time.monotonic()

  def _save(self, **changes):
    self._settings, self._read_time = {**self._settings, **changes}, time.monotonic()
    try:
      standby_storage.save(PARAM, self._settings)
    except OSError:
      cloudlog.exception("see-through settings not saved")

  def _toggle(self):
    self._save(enabled=not self._settings["enabled"])

  def _next_eye(self):
    self._save(eye=(self._settings["eye"] + 2) % 3 - 1)

  def _move(self, step: int):
    self._save(distance=int(np.clip(self._settings["distance"] + step, *DISTANCE_LIMITS)))

  def _handle_mouse_event(self, mouse_event: MouseEvent) -> None:
    """Dragging moves the picture with the finger."""
    pos = mouse_event.pos
    if mouse_event.left_pressed:
      self._drag_from = pos if pos.y < self._rect.y + self._rect.height - BAR_HEIGHT else None
    elif self._drag_from is not None:
      mm = 1000 * SCREEN_SIZE[0] / self._rect.width
      right, down = self._settings["shift"]
      moved = np.clip([right + mm * (pos.x - self._drag_from.x), down + mm * (pos.y - self._drag_from.y)], -SHIFT_LIMIT, SHIFT_LIMIT)
      self._settings = {**self._settings, "shift": moved.tolist()}
      self._drag_from = pos
      if mouse_event.left_released:
        self._drag_from = None
        self._save()

  def _prepare(self) -> None:
    if self._drag_from is None and time.monotonic() - self._read_time > 0.5:
      self._read()  # Galaxy may have changed something
    see_through.use(self._settings)
    self._live = see_through.prepare()

  def _render(self, rect: rl.Rectangle):
    if not in_park():
      self._close()
      return
    if self._live:
      see_through.draw(rect)
    hint = (tr("camera starting") if not self._live else tr("Looking for your face") if not see_through.face_seen else
            tr("Choose one eye, close the other, and drag the picture into line. Too small: tap +. Too big: tap -."))
    self._band(rl.Rectangle(rect.x, rect.y, rect.width, 110))
    gui_label(rl.Rectangle(rect.x, rect.y, rect.width, 110), hint, font_size=42, alignment=TextAlignment.CENTER)

    bar = rl.Rectangle(rect.x, rect.y + rect.height - BAR_HEIGHT, rect.width, BAR_HEIGHT)
    self._band(bar)
    self._switch.set_text(tr("See-Through: On") if self._settings["enabled"] else tr("See-Through: Off"))
    x, y = bar.x + 40, bar.y + 30
    for button, width in ((self._switch, 480), (self._eye, 330), (self._closer, 120), (None, 240), (self._farther, 120),
                          (self._recenter, 310), (self._done, 260)):
      cell = rl.Rectangle(x, y, width, 130)
      if button is None:
        gui_label(cell, f"{self._settings['distance']} cm", font_size=60, font_weight=FontWeight.BOLD, alignment=TextAlignment.CENTER)
      else:
        button.render(cell)
      x += width + 36

  @staticmethod
  def _band(rect: rl.Rectangle):
    rl.draw_rectangle_rec(rect, rl.Color(0, 0, 0, 170))


@cache
def _setup_page() -> SeeThroughSetup:
  return SeeThroughSetup()


def open_setup() -> bool:
  if not supported() or not in_park():
    return False
  gui_app.push_widget(_setup_page())
  return True


def with_settings_row(rows: tuple[FeatureRow, ...], owner: SeeThroughOwner) -> tuple[FeatureRow, ...]:
  """Standby Mode's page on the comma itself, with See-Through Screen under the timer: a switch that also opens the set-up page."""
  if not supported():
    return rows
  row = replace(owner.rows()[0], page=PARAM, open_label="Calibrate")
  after = next((i for i, other in enumerate(rows, 1) if other.key == SCREEN_OFF_MINUTES), len(rows))
  return rows[:after] + (row,) + rows[after:]
