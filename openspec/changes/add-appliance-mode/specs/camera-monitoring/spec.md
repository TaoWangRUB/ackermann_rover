## ADDED Requirements

### Requirement: Colour image brightness
The cam_probe SHALL report the mean brightness of the colour image in `CamStatus` on a scale of 0 to 255. It SHALL measure one frame per period (default 500 ms, 0 switches it off) from every 16th pixel in both directions. It SHALL report -1 when nothing was measured in the last 3 s, when the image encoding is not an 8-bit grey, RGB or BGR format, or when the image data does not fit its stated size.

#### Scenario: Normal light
- **WHEN** 8-bit colour frames arrive
- **THEN** `brightness` SHALL be their sampled mean, measured at most once per period

#### Scenario: Images stop
- **WHEN** no colour frame was measured for more than 3 s
- **THEN** `brightness` SHALL be -1

#### Scenario: Unknown encoding
- **WHEN** the colour image has another encoding, for example a Bayer pattern
- **THEN** `brightness` SHALL be -1

### Requirement: Exposure and gain limits of the colour camera
The camera driver SHALL offer the limits an operator may set as read-only parameters `rgb_camera.exposure_limits` and `rgb_camera.gain_limits`, read from the connected camera. The unit of exposure is 100 microseconds. The upper exposure limit SHALL be no longer than one frame at the running frame rate (333 at 30 frames per second), so that the exposure does not lower the frame rate. A change of exposure or gain SHALL take effect without a restart of the camera.

#### Scenario: 30 frames per second
- **WHEN** the colour stream runs at 30 frames per second and the camera allows longer exposures
- **THEN** the upper limit SHALL be 333

### Requirement: Exposure and gain are kept until the rover restarts
The camera driver SHALL read exposure and gain from the settings file given by the launch argument at its start. It SHALL use the launch values when there is no file, when the file is not understood, or when a value is outside the limits. The file lies in memory and is gone after a power-off.

#### Scenario: Camera restart
- **GIVEN** the operator set exposure 200 and gain 64
- **WHEN** the camera driver restarts
- **THEN** it SHALL start with exposure 200 and gain 64

#### Scenario: Power-on
- **WHEN** the rover was switched off and on
- **THEN** the camera SHALL start with the launch values

#### Scenario: Damaged file
- **WHEN** the settings file holds something else than the two whole numbers
- **THEN** the camera SHALL start with the launch values
