"""Gives See-Through Screen the head position that StarPilot hands to hooks on its road view."""


def road(next_call, settings, *args, **kwargs):
  # See-Through Screen asks by having its HeadRequest (openpilot/starpilot/ui/see_through.py) drawn in place of the road view.
  view = args[0]
  if type(view).__name__ == "HeadRequest":
    view.head_pose = next_call.head_pose
    return None
  return next_call(*args, **kwargs)
