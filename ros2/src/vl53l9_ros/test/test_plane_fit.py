import numpy as np

from vl53l9_ros.plane_fit import fit_plane, rot_to_quat


def _rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def test_tilted_plane_with_outliers():
    rng = np.random.default_rng(1)
    n_true = np.array([0.0, -np.sin(0.3), -np.cos(0.3)])      # faces the sensor
    u = rng.uniform(-0.4, 0.4, (300, 2))
    e1 = np.array([1.0, 0, 0])
    e2 = np.cross(n_true, e1)
    pts = np.array([0, 0, 1.5]) + u[:, :1] * e1 + u[:, 1:] * e2
    pts += rng.normal(0, 0.003, pts.shape) * n_true
    out = rng.uniform([-1, -1, 0.3], [1, 1, 3], (60, 3))
    p = fit_plane(np.vstack([pts, out]), threshold=0.02, rng=rng)
    assert p is not None
    assert np.allclose(p.normal, n_true, atol=0.01)
    assert p.inliers[:300].mean() > 0.97
    assert p.rms < 0.006
    assert abs(abs(p.d) - 1.5 * np.cos(0.3)) < 0.01


def test_quat_matches_axes():
    rng = np.random.default_rng(2)
    pts = rng.normal(size=(100, 3)) * [0.5, 0.1, 0.002] + [0, 0, 2]
    p = fit_plane(pts, threshold=0.02, rng=rng)
    assert np.isclose(np.linalg.det(p.axes), 1.0)
    assert np.allclose(_rot(rot_to_quat(p.axes.T)), p.axes.T, atol=1e-6)


def test_too_few_points():
    assert fit_plane(np.zeros((5, 3)), min_inliers=10) is None


def test_roi_volume():
    from vl53l9_ros.plane_fit_node import frustum_section, quat_to_rot, roi_corner_rays
    # full image: corner rays sit exactly on the FOV edges
    r = roi_corner_rays(54, 42, (0, 53, 0, 41), 55.0, 42.0)
    assert np.isclose(np.degrees(np.arctan2(r[1, 0], r[1, 2])), 27.5)
    assert np.isclose(np.degrees(np.arctan2(r[2, 1], r[2, 2])), 21.0)
    # left half ends at the optical axis
    left = roi_corner_rays(54, 42, (0, 26, 0, 41), 55.0, 42.0)
    assert np.isclose(left[1, 0], 0.0, atol=1e-9) and left[0, 0] < 0
    # optical -> link (rpy -90, 0, -90): optical z (forward) maps to link x
    rot = quat_to_rot(-0.5, 0.5, -0.5, 0.5)
    assert np.allclose(rot @ [0, 0, 1], [1, 0, 0]) and np.allclose(rot @ [1, 0, 0], [0, -1, 0])
    near, far = frustum_section(left @ rot.T, np.zeros(3), 0.3, 1.5)
    assert np.allclose(near[:, 0], 0.3) and np.allclose(far[:, 0], 1.5)
    # left half of the image = +y (left) in the link frame
    assert np.all(far[:, 1] >= -1e-9) and np.isclose(far[0, 1], 1.5 * np.tan(np.radians(27.5)))


def test_plane_results():
    from vl53l9_ros.stats_window import plane_results
    d1 = {'mean_x_m': 1.000, 'normal': [0.0, 0.0, -1.0]}
    a = np.radians(5.0)
    d2 = {'mean_x_m': 1.012, 'normal': [np.sin(a), 0.0, -np.cos(a)]}
    dx, theta = plane_results(d1, d2)
    assert np.isclose(dx, 0.012) and np.isclose(theta, 5.0)
    assert np.isclose(plane_results(d1, d1)[1], 0.0)


def test_axis_cut():
    from vl53l9_ros.plane_fit_node import axis_cut, quat_to_rot
    rot = quat_to_rot(-0.5, 0.5, -0.5, 0.5)       # optical -> link
    # wall 1.2 m in front of the sensor, facing it: optical z = 1.2 -> n=(0,0,-1), d=1.2
    assert np.isclose(axis_cut([0, 0, -1], 1.2, rot, np.zeros(3)), 1.2)
    # tilted 30 deg about the optical y axis, still passing through (0, 0, 1.2)
    a = np.radians(30)
    n = np.array([np.sin(a), 0, -np.cos(a)])
    d = -float(n @ [0, 0, 1.2])
    assert np.isclose(axis_cut(n, d, rot, np.zeros(3)), 1.2)
    # sensor link offset 0.1 m along x from the target frame origin
    assert np.isclose(axis_cut([0, 0, -1], 1.2, rot, np.array([0.1, 0, 0])), 1.3)
    # plane parallel to the axis
    assert axis_cut([1, 0, 0], 0.5, rot, np.zeros(3)) is None


def test_section_line():
    from vl53l9_ros.plane_fit_node import axis_cut, quat_to_rot, section_line
    rot = quat_to_rot(-0.5, 0.5, -0.5, 0.5)       # optical -> link
    # wall facing the sensor at 1.2 m: vertical line x = 1.2, angle 0
    x0, u = section_line([0, 0, -1], 1.2, rot, np.zeros(3), 0.0)
    assert np.isclose(x0, 1.2) and np.allclose(u, [0, 0, 1])
    # plane tilted 20 deg about link y (leaning back): optical normal via link normal
    a = np.radians(20)
    n_link = np.array([-np.cos(a), 0, -np.sin(a)])
    n_opt = rot.T @ n_link
    d = -float(n_link @ [1.0, 0, 0])               # passes through link (1, 0, 0)
    x0, u = section_line(n_opt, d, rot, np.zeros(3), 0.0)
    assert np.isclose(x0, 1.0) and np.isclose(np.degrees(np.arctan2(u[0], u[2])), -20.0)
    # y offset matters only if the plane is turned about z
    b = np.radians(30)
    n_link = np.array([-np.cos(b), -np.sin(b), 0])
    d = -float(n_link @ [1.0, 0, 0])
    x0_0, _ = section_line(rot.T @ n_link, d, rot, np.zeros(3), 0.0)
    x0_1, _ = section_line(rot.T @ n_link, d, rot, np.zeros(3), 0.2)
    assert np.isclose(x0_0, axis_cut(rot.T @ n_link, d, rot, np.zeros(3)))
    assert np.isclose(x0_1 - x0_0, -0.2 * np.tan(b))


def test_section_dx_range():
    from vl53l9_ros.stats_window import section_dx_range
    base = {'img_h': 42, 'fov_v_deg': 42.0}
    # two vertical walls 10 mm apart: dx is 10 mm on every row
    d1 = dict(base, roi_rows=[0, 41], section_x0_m=1.0, section_dir=[0.0, 1.0])
    d2 = dict(base, roi_rows=[5, 30], section_x0_m=1.01, section_dir=[0.0, 1.0])
    lo, hi, r_lo, r_hi = section_dx_range(d1, d2)
    assert (r_lo, r_hi) == (5, 30) and np.isclose(lo, 0.01) and np.isclose(hi, 0.01)
    # plane 2 leans back 10 deg: top rows (small r, z > 0) farther away, so dx grows upwards
    a = np.radians(10)
    d2 = dict(d2, section_x0_m=1.0, section_dir=[np.sin(a), np.cos(a)])
    lo, hi, _, _ = section_dx_range(d1, d2)
    assert lo < 0 < hi
    # no shared rows
    assert section_dx_range(dict(d1, roi_rows=[0, 10]), dict(d2, roi_rows=[20, 41])) is None
