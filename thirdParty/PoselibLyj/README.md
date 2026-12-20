# PoselibLyj

`PoselibLyj` is the small, standalone subset used by this project for:

- calibrated relative pose estimation (Nister five-point solver plus RANSAC);
- homography estimation (four-point solver plus RANSAC).

It requires only Eigen 3 and is compiled as C++14. The minimum supported
Microsoft compiler is Visual Studio 2017 (MSVC 19.10).

When used from the repository root, select this backend with
`-DSLAM_LYJ_USE_EXTERNAL_POSELIB=OFF`.

Public headers are under `PoselibLyj/`. Link the `poseliblyj` target (or the
`PoselibLyj::PoselibLyj` alias). Input points for `ransac_relpose` must already
be normalized camera coordinates; `HomographyOptions::max_error` uses the same
units as its input points.

For fisheye or other camera models, use `ransac_relpose_camera`. Supply the
unit bearing rays returned by camera unprojection and the `3x2` Jacobian of
each ray with respect to its pixel coordinates. This follows PoseLib's
tangent-Sampson scoring and camera-aware pose refinement while keeping the
camera model outside this standalone library.

The adapted PoseLib five-point solver retains its BSD-3-Clause notice in
`LICENSE.pose5pt`.
