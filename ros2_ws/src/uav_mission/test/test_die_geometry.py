"""Die detector geometry: pixel -> body offset, mounting, tilt, size-based height."""
import math

import pytest

from uav_mission.die_geometry import (focal_px, height_from_die, image_to_body, pixel_to_offset,
                                      roll_pitch_from_quat)

W, H, FOV = 1920, 1200, 82.0


def project(fwd, left, height, image_top='forward'):
    """Pixel where a level camera (image top = drone forward) sees ground point (fwd, left)."""
    assert image_top == 'forward'
    f = focal_px(W, FOV)
    return W / 2 - left / height * f, H / 2 - fwd / height * f


def test_image_center_is_straight_below():
    assert pixel_to_offset(W / 2, H / 2, W, H, FOV, 3.0) == pytest.approx((0.0, 0.0))


def test_image_edge_is_half_the_field_of_view():
    fwd, left = pixel_to_offset(W, H / 2, W, H, FOV, 3.0)       # right edge, middle row
    assert fwd == pytest.approx(0.0) and left == pytest.approx(-3.0 * math.tan(math.radians(41)))
    fwd, left = pixel_to_offset(W / 2, 0, W, H, FOV, 3.0)       # top edge = forward
    assert fwd > 0 and left == pytest.approx(0.0)


def test_round_trip_and_scales_with_height():
    for fwd, left, h in [(0.4, -0.7, 3.0), (-1.0, 1.2, 3.0), (0.2, 0.1, 1.5)]:
        u, v = project(fwd, left, h)
        assert pixel_to_offset(u, v, W, H, FOV, h) == pytest.approx((fwd, left))
    u, v = project(0.5, 0.5, 3.0)
    assert pixel_to_offset(u, v, W, H, FOV, 6.0) == pytest.approx((1.0, 1.0))


@pytest.mark.parametrize('top, up_is, right_is', [
    ('forward', (1, 0), (0, -1)), ('left', (0, 1), (1, 0)),
    ('back', (-1, 0), (0, 1)), ('right', (0, -1), (-1, 0))])
def test_mountings(top, up_is, right_is):
    assert image_to_body(1.0, 0.0, top) == pytest.approx(up_is)
    assert image_to_body(0.0, 1.0, top) == pytest.approx(right_is)


def test_mounting_is_a_rotation_not_a_mirror():
    """Turning the image top from forward to left (90 deg counter-clockwise from above) turns the
    image right from the drone's right to its forward."""
    for top in ('forward', 'left', 'back', 'right'):
        uf, ul = image_to_body(1.0, 0.0, top)
        rf, rl = image_to_body(0.0, 1.0, top)
        assert uf * rl - ul * rf == pytest.approx(-1.0)     # right is 90 deg clockwise of up


def test_unknown_mounting_rejected():
    with pytest.raises(ValueError):
        pixel_to_offset(0, 0, W, H, FOV, 3.0, image_top='down')


def test_nose_down_sees_behind_and_roll_right_sees_left():
    h, tilt = 3.0, math.radians(5)
    fwd, left = pixel_to_offset(W / 2, H / 2, W, H, FOV, h, pitch=tilt)    # +pitch = nose down (FLU)
    assert fwd == pytest.approx(-h * math.tan(tilt)) and left == pytest.approx(0.0)
    fwd, left = pixel_to_offset(W / 2, H / 2, W, H, FOV, h, roll=tilt)     # +roll = right side down
    assert left == pytest.approx(h * math.tan(tilt)) and fwd == pytest.approx(0.0)


def test_tilt_correction_recovers_true_offset():
    """A die straight below a drone pitched 5 deg nose-down appears forward of the image center;
    with the pitch passed in, the offset is ~0 again (without it, ~26 cm off at 3 m)."""
    h, tilt = 3.0, math.radians(5)
    f = focal_px(W, FOV)
    v = H / 2 - math.tan(tilt) * f            # straight down is tilt degrees forward of the axis
    level = pixel_to_offset(W / 2, v, W, H, FOV, h)
    assert level[0] == pytest.approx(h * math.tan(tilt))
    assert pixel_to_offset(W / 2, v, W, H, FOV, h, pitch=tilt) == pytest.approx((0.0, 0.0), abs=1e-9)


def test_no_ground_hit():
    assert pixel_to_offset(W / 2, H / 2, W, H, FOV, 0.0) is None
    assert pixel_to_offset(W / 2, 0, W, H, FOV, 3.0, pitch=math.radians(-80)) is None   # nose up: top edge sees sky


def test_roll_pitch_from_quat():
    r, p, y = math.radians(4), math.radians(-6), math.radians(120)
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    q = (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
         cr * cp * cy + sr * sp * sy)
    assert roll_pitch_from_quat(*q) == pytest.approx((r, p))


def test_height_from_die_matches_track_dice_formula():
    side, die = 55.0, 0.1524
    ground = die * W / side                                   # track_dice.estimate_height_meters
    expected = (ground / 2) / math.tan(math.radians(FOV / 2))
    assert height_from_die(side, W, FOV, die) == pytest.approx(expected)
    assert height_from_die(0, W, FOV, die) is None
