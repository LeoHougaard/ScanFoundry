# SPDX-License-Identifier: AGPL-3.0-or-later
"""Exercise the native optical path in memory, on CPU and OpenCL. No camera."""
import unittest
import zlib

import numpy as np
import test_native

if not test_native.EXE.is_file():
    raise unittest.SkipTest("Build Scan.exe first")
if not test_native.HAS_CALIBRATION:
    raise unittest.SkipTest("Requires scanner-specific calibration.json")

from range_checks import HERE, sample_surface, synthetic
from range_checks import BASE, FX, pack, simulate, study, truth_stats


def marker_fixture(n=240):
    data, ideal = simulate("face", n=n, seed=9347, jitter=0.)
    rng = np.random.default_rng(11829)
    theta = np.arange(15)*2*np.pi/15
    dots = np.c_[37*np.cos(theta), 33*np.sin(theta), np.zeros(len(theta))]
    stamp = np.arange(len(data["poses"]), dtype="<f8")*.054 + 2
    measurements = []
    for i, (t, pose) in enumerate(zip(stamp, data["poses"])):
        cam = (dots - pose[:, 3]) @ pose[:, :3]
        # Common row and independent position noise plus depth noise.
        shift = rng.normal(0, .16, len(dots))
        left = FX*cam[:, 0]/cam[:, 2] + shift + rng.normal(0, .05, len(dots))
        right = FX*(cam[:, 0]-BASE)/cam[:, 2] - shift + rng.normal(0, .05, len(dots))
        row = FX*cam[:, 1]/cam[:, 2] + rng.normal(0, .07, len(dots))
        z = FX*BASE/(left-right)
        xyz = np.c_[left*z/FX, row*z/FX, z]
        if i % 3 == 1:
            measurements.extend([[t-.01, *v] for v in xyz+[.34, 0., 0.]])
        measurements.extend([[t, *v] for v in xyz])
    data.update(observations=np.array(measurements, "<f8"), marker_model=np.array([1], "<i4"),
                markers=dots, frame_times=stamp)
    data["poses"][:, :, 3] += rng.normal(0, .047, (len(stamp), 3))
    return data, ideal


class RangeTests(unittest.TestCase):
    def capture(self, data, *flags, command="study-depth"):
        return study(test_native.EXE, command, pack(data), ["--keep-plate", *flags])

    def test_same_returns_and_rows(self):
        data, truth = simulate("arc", n=220)
        before, base = self.capture(data, "--recorded-depth")
        after, info = self.capture(data)
        fit = info["depth_fit"]
        self.assertTrue(fit["recognized"])
        self.assertGreater(fit["adjusted"], len(after)*.75)
        self.assertFalse(base["depth_fit"]["active"])
        self.assertLessEqual(fit["max_displacement_mm"], .58)
        np.testing.assert_array_equal(before["id"], after["id"])
        np.testing.assert_array_equal(before["cam"], data["xyz"][after["id"]])
        self.assertTrue(np.isfinite(after["world"]).all())
        a, b = (x["cam"].astype(float) for x in (before, after))
        change = FX*(a[:, 1]/a[:, 2]-b[:, 1]/b[:, 2])
        self.assertLess(abs(change).max(), .001)
        disparity = FX*BASE*(1/a[:, 2]-1/b[:, 2])
        self.assertLess(abs(disparity).max(), 1.301)
        self.assertEqual(np.count_nonzero(after["weight"] == 0), fit["unsupported"])
        self.assertLess(fit["unsupported"], .1*len(after))
        # Check *every* measurement, including those not used for spacing.
        p, q = (truth_stats(x["world"], "arc")["p95_mm"] for x in (before, after))
        self.assertLess(q, .6*p)
        d, e = (np.linalg.norm(x["world"]-truth[x["id"]], axis=1) for x in (before, after))
        self.assertLess(np.median(e), .75*np.median(d))
        repeated, _ = self.capture(data)
        np.testing.assert_array_equal(after, repeated)

    def test_clean_single_angle_and_unknown_geometry(self):
        for options in [dict(noise=0., jitter=0.), dict(fixed=True), dict()]:
            data, _ = simulate("face", n=80, **options)
            if not options:
                # Change the subpixel row signature without changing the frame count.
                data["xyz"][:, 1] += data["xyz"][:, 2]*.25/FX
            hits, report = self.capture(data)
            fit = report["depth_fit"]
            self.assertEqual(fit["recognized"], bool(options))
            self.assertFalse(fit["active"])
            np.testing.assert_array_equal(hits["cam"], data["xyz"][hits["id"]])
            np.testing.assert_array_equal(hits["weight"], 1.)

    def test_opt_out_and_spacing(self):
        data, _ = simulate("steps", n=200)
        all_rows, header = self.capture(data, "--evidence", "all")
        np.testing.assert_array_equal(all_rows["cam"], data["xyz"])
        self.assertFalse(header["depth_fit"]["active"])
        points, info = self.capture(data, "--distance", ".50", command="study-points")
        self.assertGreater(len(points), 600)
        self.assertEqual(info["points"], len(points))
        self.assertEqual(info["eligible"]-info["retained_samples"], info["depth_fit"]["unsupported"])
        self.assertTrue(np.isfinite(points).all())
        for i in range(0, len(points), 80):
            z = points[i:i+80, None, :] - points[None, :, :]
            squared = np.einsum("ijk,ijk->ij", z, z)
            j = np.arange(len(z))
            squared[j, i+j] = np.inf
            self.assertGreaterEqual(squared.min(), .25-1.e-5)

    def test_marker_holdout_and_tracking_gaps(self):
        data, _ = marker_fixture(170)
        hits, meta = self.capture(data)
        fit = meta["depth_fit"]
        self.assertEqual(fit["aligned_passes"], 1)
        self.assertGreater(fit["adjusted_frames"], 100)
        self.assertLessEqual(fit["pose_bound_mm"], .20)
        self.assertGreater(fit["marker_checks"], 300)
        for unit in ("mm", "px"):
            old, new = fit["marker_median_"+unit]
            self.assertLess(new, old)
        del data["frame_times"]
        gap, meta = self.capture(data)
        self.assertEqual(meta["depth_fit"]["adjusted_frames"], 0)
        self.assertFalse(np.array_equal(hits["world"], gap["world"]))

    def test_stored_optics(self):
        data, _ = marker_fixture(170)
        key = zlib.crc32((HERE/"calibration.json").read_bytes())
        # Reconstruct the same rows using a custom recorded scale and bias.
        bias, scale = .3, 1.0048
        xyz = data["xyz"]
        xyz *= (scale / (1. + bias*xyz[:, 2]/(FX*BASE)))[:, None]
        data["rectified_camera"] = np.array([key, 1, scale] + [bias]*11, "<f8")
        _, meta = self.capture(data)
        self.assertTrue(meta["depth_fit"]["recognized"])
        self.assertEqual(meta["depth_fit"]["adjusted_frames"], 0)  # constrained turn
        data["rectified_camera"][0] = key ^ 1
        hits, meta = self.capture(data)
        self.assertFalse(meta["depth_fit"]["recognized"])
        np.testing.assert_array_equal(hits["cam"], xyz[hits["id"]])
        data["rectified_camera"][2] = float("nan")
        with self.assertRaisesRegex(RuntimeError, "stereo correction"):
            self.capture(data)

    def test_unreliable_tracking_preserves_input(self):
        data, _ = simulate("ripple", n=100)
        data["errors"][:] = .33
        before, _ = self.capture(data, "--recorded-depth")
        after, meta = self.capture(data)
        self.assertTrue(meta["depth_fit"]["recognized"])
        self.assertFalse(meta["depth_fit"]["active"])
        np.testing.assert_array_equal(after, before)

    def test_agent_can_compare_without_exporting(self):
        import inspire
        from unittest.mock import patch
        import tempfile
        from pathlib import Path
        data, _ = simulate("ripple", n=160)
        with patch.object(inspire, "ENGINE", test_native.EXE), tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"comparison.npz"
            path.write_bytes(pack(data))
            def invoke(command, *flags):
                return inspire.main(inspire.parser().parse_args([command, str(path), "--dry-run", *flags]))
            original = invoke("points", "--recorded-depth")
            new = invoke("points")
            self.assertFalse(original["depth_fit"]["active"])
            self.assertGreater(new["depth_fit"]["adjusted"], 1000)
            self.assertEqual(new["eligible"], original["eligible"])
            self.assertFalse(invoke("mesh", "--object", "metal", "--recorded-depth")["depth_fit"]["active"])
            self.assertGreater(invoke("mesh", "--object", "metal")["depth_fit"]["verified_vertices"], 100)
            self.assertEqual([path], list(Path(temp).iterdir()))

    def test_partial_arc_preserves_marker_reference(self):
        data, _ = marker_fixture(300)
        # Preserve the recorded timestamps and change the *observed arc*
        # by taking a contiguous part of the trajectory.
        end = 56
        data["xyz"] = data["xyz"][:data["lengths"][:end].sum()]
        for key in ("lengths", "poses", "errors", "frame_times"):
            data[key] = data[key][:end]
        data["observations"] = data["observations"][data["observations"][:, 0] <= data["frame_times"][-1]]
        raw, _ = self.capture(data, "--recorded-depth")
        corrected, meta = self.capture(data)
        fit = meta["depth_fit"]
        self.assertEqual(fit["anchored_passes"], 1)
        self.assertLessEqual(fit["pose_bound_mm"], .20)
        np.testing.assert_array_equal(raw["id"], corrected["id"])
        # Invert the input pose for each camera row to measure only the
        # rigid camera shift, excluding any depth changes along that row.
        frame = np.repeat(np.arange(end), data["lengths"])[corrected["id"]]
        poses = data["poses"][frame]
        expected = np.einsum("nij,nj->ni", poses[:, :, :3], corrected["cam"]) + poses[:, :, 3]
        self.assertLess(np.max(np.linalg.norm(expected - corrected["world"], axis=1)), .201)

    def test_turn_comparison_uses_only_common_locations(self):
        from range_checks import compare_grids
        def face(ids, heights):
            return {"a": (np.array(ids), np.array(heights)), "missing": (np.array([]), np.array([]))}
        a = face([1, 2, 4], [5., 2., 3.])
        b = face([2, 4], [2.2, 3.4])
        c = face([1, 4], [5., 3.1])
        result = compare_grids({"recorded": [a, b], "adaptive": [a, c]})
        for key in ("recorded", "adaptive"):
            self.assertEqual(result[key]["a"]["n"], 1)
            self.assertEqual(result[key]["a"]["overlap"], 2)
            self.assertEqual(result[key]["missing"]["n"], 0)
        self.assertAlmostEqual(result["pooled"]["recorded"]["median_mm"], .4)
        self.assertAlmostEqual(result["pooled"]["adaptive"]["median_mm"], .1)

    def test_relief_survives(self):
        check = synthetic(test_native.EXE, "ripple", 8094)
        base, new = check["recorded"], check["adaptive"]
        self.assertGreater(new["coverage"], .97)
        self.assertGreater(new["mesh_fit"]["verified_vertices"], 1000)
        self.assertLess(new["surface"]["p95_mm"], .55*base["surface"]["p95_mm"])
        self.assertLess(new["mesh"]["p95_mm"], base["mesh"]["p95_mm"])
        self.assertGreater(new["surface"]["amplitude_mm"][0], .075)
        self.assertGreater(new["mesh"]["amplitude_mm"][1], .005)
        self.assertGreater(new["mesh"]["amplitude_mm"][0], base["mesh"]["amplitude_mm"][0])

    def test_dense_relief_and_smooth_control(self):
        # Same stripes, viewpoints and noise model. A narrower aperture
        # should earn weight on the ripples, rarely on the smooth control.
        flags = ["--object", "metal", "--full-scene"]
        for kind in ("face", "ripple"):
            with self.subTest(kind=kind):
                raw = pack(simulate(kind, seed=3574, n=1840)[0])
                samples, info = study(test_native.EXE, "study", raw, flags, surface=kind)
                fit = info["depth_fit"]
                self.assertGreater(info["probe_coverage"], .98)
                self.assertGreater(fit["local_fit_vertices"], 10000)
                self.assertLessEqual(fit["local_fit_vertices"], fit["verified_vertices"])
                self.assertLessEqual(fit["fine_scale_vertices"], fit["local_fit_vertices"])
                fraction = fit["fine_scale_vertices"] / fit["local_fit_vertices"]
                surface = truth_stats(samples, kind)
                if kind == "face":
                    self.assertLess(fraction, .08)
                    self.assertLess(surface["p95_mm"], .03)
                else:
                    self.assertGreater(fraction, .55)
                    self.assertLess(surface["p95_mm"], .055)
                    slow, fine = surface["amplitude_mm"]
                    self.assertTrue(.075 < slow < .105)
                    self.assertTrue(.018 < fine < .055)

    def test_curved_groove_and_freeform_surface(self):
        # A smooth but featureless surface could pass the face test.
        # Check feature position and depth separately on a curved part.
        flags = ["--object", "metal", "--full-scene"]
        for kind in ("groove", "freeform"):
            with self.subTest(kind=kind):
                raw = pack(simulate(kind, seed=8429, n=1840)[0])
                points, info = study(test_native.EXE, "study", raw, flags, surface=kind)
                fit = truth_stats(points, kind)
                self.assertGreater(info["probe_coverage"], .98)
                self.assertLess(fit["p95_mm"], .065)
                if kind == "groove":
                    self.assertAlmostEqual(fit["groove_radius_mm"], 6.25, delta=.05)
                    self.assertAlmostEqual(fit["groove_depth_mm"], .24, delta=.055)

    def test_detail_width_responds_to_measured_relief(self):
        # Change only the local fit on the same supported bead. The mesh
        # pitch, poses and XY probes stay fixed throughout.
        raw = pack(simulate("bead", seed=6541, n=2450)[0])
        peaks = []
        for width in (.30, 1.20):
            flags = ["--object", "metal", "--full-scene", "--pitch", ".12", "--feature-mm", str(width)]
            points, info = study(test_native.EXE, "study", raw, flags, surface="bead")
            self.assertEqual(info["feature_mm"], width)
            self.assertTrue(info["feature_applied"])
            self.assertGreater(info["depth_fit"]["curve_checks"], 100)
            self.assertGreater(info["probe_coverage"], .98)
            metrics = truth_stats(points, "bead")
            self.assertLess(metrics["p95_mm"], .055)
            peaks.append(metrics["crest_mm"])
        self.assertGreater(peaks[0], peaks[1])
        self.assertLess(peaks[0], .15)

    def test_local_fitting_balances_noise_and_relief_on_one_surface(self):
        from range_checks import MIXED_SCANS, surface_study
        report = surface_study(test_native.EXE, MIXED_SCANS[:1])
        self.assertGreater(report["trials"][0]["coverage"], .99)
        rms = report["rms_mm"]
        auto = rms["adaptive"]
        self.assertLess(auto["smooth"], rms["narrow"]["smooth"])
        self.assertLess(auto["relief"], rms["broad"]["relief"])
        self.assertLess(auto["both"], rms[report["best_fixed"]]["both"])

    def test_detail_is_a_bounded_fit_on_the_same_faces(self):
        # No marker bundle in this synthetic archive. Isolate the vertex
        # fit from pose corrections and test even the thinnest triangles.
        raw = pack(simulate("steps", seed=381, n=890)[0])
        flags = ["--object", "metal", "--full-scene"]
        def triangles(*extra):
            return study(test_native.EXE, "study", raw, [*flags, *extra], surface="triangles")
        before, fast = triangles("--fast")
        after, detail = triangles("--detail")
        self.assertEqual(fast["connectivity"], detail["connectivity"])
        repeat, precision = triangles("--precision")
        self.assertTrue(precision["precision"])
        self.assertGreater(precision["repeat_vertices"], 100)
        self.assertEqual(fast["connectivity"], precision["connectivity"])
        self.assertGreater(np.abs(repeat-after).max(), .00001)
        self.assertLessEqual(np.linalg.norm(repeat-before, axis=2).max(), .0951)
        self.assertGreater(detail["depth_fit"]["local_fit_vertices"], 1000)
        self.assertTrue(np.isfinite(after).all())
        self.assertLessEqual(np.linalg.norm(after-before, axis=2).max(), .0951)
        def normals(t):
            return np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0])
        a, b = normals(before), normals(after)
        na, nb = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1)
        self.assertTrue(np.all(nb >= .4999*na))
        self.assertTrue(np.all((a*b).sum(axis=1) >= .9399*na*nb))
        _, recorded = triangles("--recorded-depth")
        self.assertEqual(recorded["depth_fit"]["local_fit_vertices"], 0)
        self.assertEqual(recorded["depth_fit"]["fine_scale_vertices"], 0)

    def test_sampling_counts_gaps_and_uses_visible_intersections(self):
        v = np.array([[-2., -2., 5.], [2., -2., 5.], [-2., 2., 5.]])
        points, fraction = sample_surface(np.vstack([v, v+[0., 0., 1.]]),
                                          np.array([[0, 1, 2], [5, 4, 3]]), "face")
        self.assertTrue(.01 < fraction < .02)
        np.testing.assert_allclose(points[:, 2], 6., atol=1.e-6)


if __name__ == "__main__":
    unittest.main()
