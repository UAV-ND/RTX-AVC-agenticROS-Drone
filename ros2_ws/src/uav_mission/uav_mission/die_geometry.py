"""Die detector geometry: pure Python, no ROS (unit-tested in test/test_die_geometry.py).

Turns the die's pixel position in the downward Arducam image into its offset from the drone in metres,
body FLU (x forward, y left), on a level ground plane `height` metres below the camera.

Camera model: pinhole, square pixels, principal point at the image center, focal length from the
horizontal field of view (82 deg for the AR0234 lens, from the datasheet). Lens distortion is ignored
(a few cm at the image edge at 3 m; the die is centered by the time it matters).

Mounting (`image_top`): the camera looks straight down; `image_top` is the direction on the drone that
the TOP edge of the image points to ('forward', 'left', 'back' or 'right'). Looking down, the image is
not mirrored, so with image_top 'forward' the image's right edge is the drone's right side.
Check it before flying: hold the drone over a die, move the die forward, and the published x must grow.

Tilt: the drone leans to move (about 3 deg at 0.5 m/s), which swings a down-looking camera's view
by height * tan(tilt), about 15 cm at 3 m. The ray through the die's pixel is rotated by the drone's
roll and pitch before it is intersected with the ground, so the offset is in the level, heading-aligned
frame the mission expects (it rotates body offsets by yaw only).
"""
import math

IMAGE_TOPS = ('forward', 'left', 'back', 'right')


def focal_px(image_width: int, hfov_deg: float) -> float:
    """Focal length in pixels from the horizontal field of view."""
    return (image_width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)


def roll_pitch_from_quat(x: float, y: float, z: float, w: float) -> tuple:
    """Roll and pitch (rad) of an ENU / FLU attitude quaternion (ROS convention, ZYX order)."""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, pitch


def image_to_body(up: float, right: float, image_top: str) -> tuple:
    """A direction given as (towards the image top, towards the image right) -> body (forward, left)."""
    if image_top == 'forward':
        return up, -right
    if image_top == 'left':
        return right, up
    if image_top == 'back':
        return -up, right
    if image_top == 'right':
        return -right, -up
    raise ValueError(f'image_top {image_top!r}: use one of {IMAGE_TOPS}')


def pixel_to_offset(u: float, v: float, image_width: int, image_height: int, hfov_deg: float,
                    height: float, image_top: str = 'forward', roll: float = 0.0, pitch: float = 0.0):
    """Offset (forward, left) in metres of the ground point seen at pixel (u, v); None if the ray
    does not hit the ground (height <= 0, or tilted past the horizon)."""
    if height <= 0:
        return None
    f = focal_px(image_width, hfov_deg)
    up, right = -(v - image_height / 2.0) / f, (u - image_width / 2.0) / f
    bf, bl = image_to_body(up, right, image_top)
    # ray in body FLU: (bf, bl, -1); level it with R = Ry(pitch) Rx(roll)
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    ry, rz = cr * bl + sr, sr * bl - cr                 # Rx(roll) @ (bf, bl, -1): y and z
    lx, ly, lz = cp * bf + sp * rz, ry, -sp * bf + cp * rz
    if lz >= -1e-6:
        return None
    t = height / -lz
    return t * lx, t * ly


def height_from_die(side_px: float, image_width: int, hfov_deg: float, die_side_m: float):
    """Camera height (m) from the die's apparent side length in pixels (the size-based estimate
    from die_tracking/track_dice.py, PR #6). A cross-check for the EKF height; None if side_px <= 0."""
    if side_px <= 0:
        return None
    return die_side_m * focal_px(image_width, hfov_deg) / side_px
