# Roadmap

- Build the [bench rover](HARDWARE.md) and film a physical patrol. Measure bus-off
  recovery, torque cutoff, braking, localization on real flooring and battery runtime.
- Repeat the comparison on another ARM64 host and on longer routes with slip and IMU
  bias. The current workshop is short and flat. Restart the stack when changing worlds.
- Test Nav2 preemption with competing clients. The workshop tests cancellation by one
  client. Define and test SROS2 permissions with separate identities before exposing
  the action endpoint. Docker scopes discovery to localhost. The prototype has no user
  accounts or per-user records and trusts valid frames on its dedicated motor bus.
  ECU authentication remains open.
- Run the GitHub workflow on a hosted runner and import the MCAP layout in Foxglove
  desktop with a developer seat. MCAP readback is already covered locally.
