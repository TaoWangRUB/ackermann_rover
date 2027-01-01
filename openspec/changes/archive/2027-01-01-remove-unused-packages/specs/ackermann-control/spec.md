## REMOVED Requirements

### Requirement: Ackermann steering command conversion
**Reason**: The node of the package `ackermann_control` was never started and nothing subscribed to
`/cmd_ackermann`. The package is removed.

**Migration**: None. No running behaviour goes away. The requirement "ros2_control Ackermann
steering controller" of this capability stays.
