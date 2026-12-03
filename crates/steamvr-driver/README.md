# tc-mocap SteamVR driver

The Windows OpenVR driver exposes virtual hip and foot trackers in SteamVR. It
exchanges tracker poses, headset and controller poses, and tracker echoes with
the desktop app over IPv4 loopback UDP.

`src/` handles communication and tracker state. `cpp/` adapts OpenVR's C++
interfaces to Rust. `package/` contains the manifest, default port settings, and
pose-only input profile. All three trackers share the profile and supply their
role-specific controller types through `Prop_ControllerType_String`. The profile
exposes `/pose/raw`. The driver leaves the render model unset.

Build on Windows x64 with MSVC and place `driver_tc_mocap.dll` beside the desktop
executable. The desktop installer copies the DLL to
`<data_dir>/steamvr/tc_mocap/bin/win64/`, installs the manifest and input profile,
writes its configured UDP ports to `resources/settings/default.vrsettings`, and
registers the package with `vrpathreg`.

The driver is experimental. SteamVR loading, tracker roles, and pose exchange
with real hardware are unverified.
