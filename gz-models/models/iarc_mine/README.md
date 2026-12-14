# IARC PFM-1 replica

`meshes/IARC_PFM-1_mine.stl` is the unmodified competition replica downloaded
from the [official IARC Resources page](http://www.aerialroboticscompetition.org/resources.php):
[original STL](http://www.aerialroboticscompetition.org/assets/downloads/IARC_PFM-1_mine.stl).
The mesh is an inert visual model, not a functional device.

The STL bounds are X = -52.9..67.1, Y = -43.4..22.6, Z = 0..21.2.
`model.sdf` treats those units as millimetres (`scale=0.001`) and centres XY
with a (-0.007, 0.0104) metre visual offset. The resulting dimensions are
120 x 66 x 21.2 mm. The material approximates the green replica in Figure 3
of the 2027 rules. No AprilTag is added. The simple box collision is a
conservative envelope, rather than the detailed mesh, to keep physics cheap.

Source retrieved November 30, 2026. The resources addendum contains older
scenario/tag instructions; the 2027 v3.1.3 rules take precedence for those.
