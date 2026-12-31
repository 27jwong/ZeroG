"""Driving conditions that turn the on-road screen on or off: Standby On/Off Conditions in Custom Display Settings."""

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.ui.display_preferences import NO_EFFECT, TURN_OFF, TURN_ON

# Braking ends openpilot's control, and the UI can see that before it sees the pedal.
TAKEOVER_WINDOW = 0.5  # s
# Turning openpilot off can look like Always On Lateral for a moment: the two are reported separately.
SETTLE = 0.25  # s
# Nothing turns the screen off while an alert that turned it on is shown, or this soon after.
ALERT_WINDOW = 1.0  # s
# With Standby Mode first, an engagement mode lights the screen again this long after the last condition that turned it
# off, so that nudging the wheel twice does not flash it.
RETURN_DELAY = 1.0  # s
MODES = {"wake_disengaged", "wake_aol", "wake_engaged"}


class ScreenWake:
  def __init__(self):
    self._confidence = FirstOrderFilter(1.0, 0.5, DT_MDL, initialized=False)  # smoothed like the confidence ball
    self._steered_at = self._drove_at = float("-inf")
    self._alerted_at = self._turned_off_at = float("-inf")
    self._held: set[str] = set()
    self._due: set[str] = set()  # conditions that have yet to turn the screen off
    self._mode = self._next_mode = ""
    self._mode_at = 0.0

  def reset(self) -> None:
    """The next drive's conditions all count as new."""
    self._held.clear()
    self._due.clear()
    self._turned_off_at = float("-inf")
    self._mode = self._next_mode = ""

  def update(self, ui, preferences, now: float, *, alert: bool = False, alert_shown: bool = False) -> int:
    """What the chosen conditions do to the screen now. Call every frame: it follows who was in control.

    TURN_ON lasts as long as its condition. TURN_OFF happens once per condition, so a tap can still light the screen.
    When both apply, the driver's priority decides. With the screen on first, turning off waits for the other condition
    or alert to end; with standby first, nothing here lights the screen while a condition set to TURN_OFF lasts.
    """
    held = {name for name, active in self._conditions(ui, preferences, now, alert, alert_shown).items() if active}
    turn_on = {name for name in held if getattr(preferences, name) == TURN_ON}
    turn_off = {name for name in held if getattr(preferences, name) == TURN_OFF}
    self._due = (self._due | (turn_off - self._held)) & turn_off
    self._held = held
    standby_first = preferences.wake_priority == TURN_OFF
    if standby_first:
      if turn_off - MODES:
        self._turned_off_at = now
      elif now - self._turned_off_at < RETURN_DELAY:
        turn_on -= MODES
    if turn_on and not (standby_first and turn_off):
      return TURN_ON
    reading = not standby_first and preferences.wake_alerts == TURN_ON and (alert_shown or now - self._alerted_at < ALERT_WINDOW)
    if reading or not self._due:
      return NO_EFFECT
    self._due.clear()
    return TURN_OFF

  def _conditions(self, ui, preferences, now: float, alert: bool, alert_shown: bool) -> dict[str, bool]:
    sm = ui.sm

    def fresh(service):
      return sm[service] if sm.valid.get(service, False) and sm.alive.get(service, False) else None

    car, control, drive, model = fresh("carState"), fresh("carControl"), fresh("selfdriveState"), fresh("modelV2")
    steering = control is not None and control.latActive
    if steering:
      self._steered_at = now
    if (control is not None and control.longActive or
        drive is not None and drive.state == log.SelfdriveState.OpenpilotState.overriding or
        car is not None and car.cruiseState.enabled and not ui.has_longitudinal_control):
      self._drove_at = now
    if control is not None and drive is not None:  # A late message leaves the mode as it was.
      mode = "wake_engaged" if drive.enabled else "wake_aol" if steering else "wake_disengaged"
      if mode != self._next_mode:
        self._next_mode, self._mode_at = mode, now
      if now - self._mode_at >= SETTLE:
        self._mode = mode
    if alert and preferences.wake_alerts == TURN_ON:
      self._alerted_at = now

    if model is not None and sm.updated["modelV2"]:
      predictions = model.meta.disengagePredictions
      confidence = (1 - max(predictions.brakeDisengageProbs or [1])) * (1 - max(predictions.steerOverrideProbs or [1]))
      if 0 <= confidence <= 1:  # not NaN, which would never leave the filter
        self._confidence.update(confidence)
    conditions = {
      "wake_alerts": alert or alert_shown and preferences.wake_alerts == TURN_OFF,
      **{name: name == self._mode for name in ("wake_disengaged", "wake_aol", "wake_engaged")},
      "wake_confidence_action": (model is not None and self._confidence.initialized and (steering or drive is not None and drive.enabled) and
                                 self._confidence.x < preferences.wake_confidence / 100),
    }
    if car is not None:
      speed = max(car.vEgoCluster or car.vEgo, 0.0) * (CV.MS_TO_KPH if ui.is_metric else CV.MS_TO_MPH)
      conditions |= {
        # Ends one mph or km/h higher, so creeping along at the limit does not flash the screen.
        "wake_speed_action": speed < preferences.wake_speed + ("wake_speed_action" in self._held),
        "wake_turn_signal": car.leftBlinker or car.rightBlinker,
        "wake_steering": car.steeringPressed and now - self._steered_at < TAKEOVER_WINDOW,
        "wake_pedals": (car.gasPressed or car.brakePressed or car.regenBraking) and now - self._drove_at < TAKEOVER_WINDOW,
      }
    return conditions
