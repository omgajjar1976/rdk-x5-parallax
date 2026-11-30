"""Walking clock of the scripted crossing pedestrian (no Webots here, so it can be tested)."""


def walk_clock(since_trigger, speed, pause_after_m=None, pause_s=0.0):
    """Seconds of walking done `since_trigger` s after the start, standing still `pause_s` once `pause_after_m` is walked."""
    if pause_after_m is None or pause_s <= 0:
        return since_trigger
    reach = pause_after_m / speed
    if since_trigger < reach:
        return since_trigger
    return reach if since_trigger < reach + pause_s else since_trigger - pause_s
