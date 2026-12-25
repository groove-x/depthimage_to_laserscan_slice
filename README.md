# depthimage_to_laserscan_slice
Convert depth image to laser scan with slicing.

## Usage

- Node: `depthimage_to_laserscan_slice_node` (see `launch/sample.launch`).
- Nodelet: `depthimage_to_laserscan_slice/DepthImageToLaserScanSliceNodelet`.
  Load it into the same process as the depth image publisher,
  so that the image reaches the scan without serialization or a copy.

The input must be a `16UC1` (or `mono16`) depth image in millimeters.
The node reads the message buffer directly and does not depend on cv_bridge or OpenCV.

The camera must be mounted upside down, and `CameraInfo` must describe the image as it is published.
The scan has one ray per image column. Its angles are evenly spaced and symmetric, from `-A` to `A`,
where `A` is the larger of the two side angles of the camera. A ray that the camera does not see is `inf`.

## License

BSD 3-Clause License. See `LICENSE`.
