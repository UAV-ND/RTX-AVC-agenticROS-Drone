"""python3 -m pytest test_mav_link_check.py   (no pymavlink needed)"""
from mav_link_check import seq_loss


def test_per_sender_gaps_and_wrap():
    ap, gcs = (1, 1), (1, 0)
    # autopilot: 254, 255, 0 (wrap, no loss), 2 (one lost); sparse sender interleaved: 7 then 20 (12 lost)
    s = [(ap, 254), (gcs, 7), (ap, 255), (ap, 0), (gcs, 20), (ap, 2)]
    assert seq_loss(s) == {ap: (4, 1), gcs: (2, 12)}
