# perception/

One RGB frame in, one detection out.

| Belongs here | Does not belong |
|---|---|
| camera wrapper, HSV segmentation, contour filtering, calibration, pixel-to-table homography | grasping logic, simulator ground truth |

A failed detection returns `detected=False`; it never returns a stale pose.

**Stage:** 4.
