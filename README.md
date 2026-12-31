# See-Through Screen for comma 3/3X

![See-Through Screen on a comma 3X, showing the front of the truck parked behind the device](images/see-through-screen.jpg)

Revamped Standby Mode for [StarPilot](https://github.com/StarPilotHQ/StarPilot), as a ZeroG module. It has two parts:

- **Standby Mode** lets you choose what turns the driving screen on/off during a drive. It replaces Turn Off Comma Screen.
- **See-Through Screen** uses the wide and driver cameras to display what is behind the device to give a see-through illusion.

**This module is for use with comma 3/3X.** It was tested on a comma 3X.

## Installing

1. In Galaxy, open ZeroG > Sources, enter `27jwong/ZeroG` under Add a source, and tap Find packages. Revamped Standby will then show up in Browse.
2. Install it while parked, with more than 6 GB free space. Give the device about 15-20 minutes to rebuild the software.
3. Restart the device.

Customize See-Through Screen in System > Custom Display Settings > Standby Mode on the comma, and with the display settings in Galaxy. Before using See-Through Screen, calibrate the alignment on the comma by navigating to Standby Mode and clicking the Calibrate button.

## Standby Mode

Stock StarPilot gives the user a standby mode which switches the screen off after a set period without any activity or alerts. The revamped Standby Mode settings add upon this by giving the user added control over what events and driving modes can affect Standby Mode, and whether they turn Standby Mode on or off.

### What changes

- **Turn Off Comma Screen has been renamed to Standby Mode.** On the comma 3/3X it also gets an Open button for its own page, which holds the On-Road Screen Off Timer, See-Through Screen and the new Standby On/Off Conditions. The comma 4 keeps its single list, with the conditions added to it.
- **There are 11 conditions, and each one can be set to Standby Mode, No Effect or Onroad UI:**

| Condition | When it applies | Default |
|---|---|---|
| Drive Starts / Drive Ends | You turn the car on/off | Onroad UI |
| New Alerts | An alert appears or changes | Onroad UI if the timer is set, otherwise No Effect |
| Disengaged / AOL / Engaged | For as long as you're in that mode | No Effect |
| Steering Override | You steer while openpilot is steering | No Effect |
| Pedal Override | You press the gas/brake while openpilot or cruise controls speed | No Effect |
| Turn Signal | A turn signal is on | No Effect |
| Low Model Confidence | The confidence ball is below a level you pick (5-95%) | No Effect |
| Low Speed | You're driving slower than a speed you pick (5-120 mph or km/h) | No Effect |

- **Conflict Priority picks which one wins when two conditions disagree.** The default is Onroad UI.
- **Galaxy gets the same settings.** The conditions are in their own card, which opens with a tap.
- **Saving a display setting from Galaxy doesn't light up a sleeping screen anymore.**

### Standby Mode Condition Interactions

- **Onroad UI** keeps the screen on for as long as the condition lasts, then your usual screen off time starts.
- **Standby Mode** turns the screen off once, when the condition starts. You can still tap to bring the screen back, and it won't turn off while you're using it.
- **If two conditions disagree,** it depends on Conflict Priority:
  - With Onroad UI, the screen stays on while any condition asks for it. Standby Mode waits for that to end (or for the alert to be gone for 1 s).
  - With Standby Mode, normal/orange alerts and other conditions can't light up the screen while a condition asks for Standby Mode. For example, with Low Speed on Standby Mode and Engaged on Onroad UI, the screen turns off as you roll up to a red light and comes back about 1 s after you're above that speed again.
- A tap or a red alert always shows the Onroad UI, whatever you picked.
- Low Speed ends 1 mph (or km/h) above the speed you pick, so the screen doesn't keep switching while you creep along.
- If you turn the screen off yourself, the conditions won't turn it back on.
- Overrides count for a minimum of 0.5s to prevent the UI from flickering.
- Manually braking also disengages openpilot. Standby Mode receives the "Disengaged" trigger before the "Pedal Override" trigger.

### Changes to Stock Behavior

With the On-Road Screen Off Timer set, engaging/disengaging used to light up the screen and restart the timer. Now it doesn't, unless you set Disengaged, AOL or Engaged to Onroad UI. Engage/Disengage/AOL chimes also no longer count as alerts because they don't have associated alert banners.

## See-Through Screen

See-Through Screen takes the picture from the wide camera and the position of your head from StarPilot's driver monitoring, then works out what you'd see through the screen from where you're sitting. The picture moves as you move your head, and it uses the gyro to stay steady over bumps and in turns. It only reads your head position - it doesn't change driver monitoring or save anything from it.

See-Through Screen is off by default, and only works on the comma 3/3X.

### Setting up See-Through Screen

1. Start the car and stay in Park.
2. On the comma, go to System > Custom Display Settings > Standby Mode and tap "Calibrate" next to See-Through Screen.
3. Make sure the first button says See-Through: On.
4. Sit the way you normally drive. Tap the eye button to choose one eye, close the other, and drag the picture until it lines up with the road around the comma. Be sure to return to your normal seated position between adjustments to check the alignment. 
5. If things look too small, tap +. If they look too big, tap -. This sets the distance from your eyes to the screen. 
6. Tap Done. If you'd rather split the difference between your eyes, set the eye button back to Both Eyes first.

The page closes by itself if you shift out of Park or a red alert comes up. Re-center undoes the dragging.

The same settings are on Galaxy's display page, with numbers in place of the dragging:

| Setting | What it does | Range | Default |
|---|---|---|---|
| See-Through Screen | Turns it on/off | Off / On | Off |
| See-Through Eye Distance | Distance from your eyes to the screen | 40-120 cm | 70 cm |
| See-Through Lined Up For | Which eye the picture lines up for | Left Eye / Both Eyes / Right Eye | Both Eyes |
| See-Through Move Right | Moves the picture right (negative is left) | -100 to 100 mm | 0 mm |
| See-Through Move Down | Moves the picture down (negative is up) | -100 to 100 mm | 0 mm |


### Limitations

- Image resolution and latency limit the convincingness of the illusion. In particular, small or fast-moving objects don't show up well.
- A single display panel can only produce an image aligned to one eye at any given time. It is recommended to align the image to your dominant eye and focus your gaze just past the device for maximum effect.
- The image is drawn as if it's 18 m away. Things much closer than that won't line up exactly.
- When you move your head, the picture follows about 0.1-0.2 s later.
- See-Through Screen FPS varies depending on what processes are sharing the GPU.
