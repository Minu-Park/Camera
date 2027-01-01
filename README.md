# Camera

Camera is a C++17 acquisition library for Basler cameras supported by the pylon SDK. It owns SDK initialization, discovery, connection state, 2D and multipart 3D grab callbacks, and the free-run latest-image drop policy.

## Capabilities

- Discover and open pylon cameras through `CameraSystem`.
- Receive 2D `CPylonImage` frames or multipart `CPylonDataContainer` payloads.
- Configure Blaze, Stereo ace, and Stereo mini stream families from the connected device class.
- Ship a Playground device plugin written against the Plugin SDK v1 (`<Playground/DevicePlugin.h>`): the standard device panel shows the declared parameters, status lines and capture actions, and no package QML is shipped.
- Redirect module diagnostics through `CameraSystem::syslog()`.

## Requirements

- CMake 3.16 or newer and a C++17 compiler.
- A Basler pylon SDK supported by the target operating system. On macOS this is the SDK framework installed at `/Library/Frameworks/pylon.framework`; pylon Viewer's embedded framework is a runtime-only bundle and is not an SDK. The SDK and Viewer must come from the same pylon release so staged libraries match the build headers.
- `PYLON_ROOT`, `PYLON_DEV_DIR`, or `pylon_DIR` when CMake cannot discover pylon automatically. On macOS every explicit hint (`pylon_cmake`, `pylon_ROOT`, `pylon_DIR`, `PYLON_ROOT`, `PYLON_DIR`, from CMake or the environment) must resolve to a framework with both `Headers/` and `pylon-targets.cmake`; an unresolved hint is a configure error that names the path instead of falling back to another install, and hints that disagree fail configuration.
- The matching supplementary package and runtime producer for supported stereo 3D devices.
- An installed Playground Plugin SDK with the original-sample frame types of GraphicsEngine 1.0.0 (source components, channel references and `addImage(id, component)`). The SDK is source-only and does not require a Qt kit. Plugin code itself includes no Qt and links no Qt Widgets, `Playground::UI` (DesignSystem) library or OpenGL dependency.

## Integration

Add the module from any consumer-owned location and link its core target:

```cmake
add_subdirectory(path/to/Camera/C++ Camera-build)
target_link_libraries(consumer PRIVATE Camera)
```

Configuring the core never searches for or links Qt. There is no widget target: the Playground device package is widget-free and the host device panel owns discovery, connect, Single, Live and feature browsing.

The core links the SDK through the module-owned `Camera::Pylon` interface target. The vendor `pylon::pylon` imported target is left unchanged; on Linux, Camera's loader-link policy is applied only to its own interface. Consumers should link `Camera` rather than modifying the vendor target.

The optional frame adapter is disabled by default and needs only the neutral GraphicsEngine contracts. Enable `CAMERA_BUILD_PLAYGROUND_ADAPTER` when compatible `GraphicsEngine::Contracts` with original-sample frame types is available (from GraphicsEngine itself or from the installed Plugin SDK). Consumers that want owned frames link `Camera::PlaygroundAdapter` and add pylon payloads to a `GraphicsFrameBuilder`; pylon source layout and frame assembly stay in `PylonGraphicsFrameAdapter`.

The optional Playground device plugin is built by one `playground_add_device_plugin()` call against the installed Plugin SDK. Enable `CAMERA_BUILD_PLAYGROUND_PLUGIN`; it enables the adapter and links the adapter library into the `CameraPlugin` module. The plugin class derives `playground::DevicePlugin` and `playground::Device`; package identity (id `camera`, display name, subtitle, version, description, icon, 3D support and vendor runtime files) is declared in that one CMake call in `C++/CMakeLists.txt`. The same call declares `GENICAM_GENTL64_PATH` as a package environment path (`runtime`, plus `runtime/stereo-mini` when the payload contains that directory), so the host sets it before the plugin loads.

The `capture()` of every image and range says what is known about the capture, without enabling chunks or changing camera settings:

| Capture information | Source |
| --- | --- |
| Vendor, model, serial number | Device information, read while connecting |
| Device time | `BslChunkTimestampValue`, else `ChunkTimestamp`, else the timestamp of the grab result; omitted when that is zero |
| Tick frequency | `GevTimestampTickFrequency` read by every capture start; 1 GHz for USB3 Vision cameras; else unknown (zero) |
| `ExposureTime` | `ChunkExposureTime` only. The parameter can be written during a capture, so it does not describe a frame |

A write of `GevIEEE1588` or `PtpEnable` switches the camera clock, so the plugin calls `Camera::forgetTimestampTickFrequency()` first and frames carry an unknown frequency until the next start. A present chunk frame id becomes the frame's `metadata().frameId`; missing values and negative sentinels are omitted while valid zero ids and times are preserved.

The adapter retains each readable original 2D or multipart SDK component as a source component. The reported pylon `EPixelType` identity stays separate from a documented exact PFNC/GigE physical layout. Original readable bytes, reported extents, padding, row layout, bit/byte order and actual component ordinal/type are retained. Valid multipart SDK components retain their source ID when available, ROI offsets and reported end-of-image padding. pylon returns source ID zero when IDs are unavailable, so an ambiguous SDK zero is not treated as a reported ID; actual reported zero offsets/padding are retained.

Images and range fields refer to channels of these source components instead of copied samples. Every standard pylon 2D format produces an image that refers to all channels of its source component, including packed Mono/Bayer 10/12, YUV422 and RGB8planar. Multipart images of coordinate and confidence parts keep their existing names and channel types, and Stereo/blaze ranges refer to coordinate, intensity, confidence and color channels directly. Calibration belongs to the referring field: for example Stereo mini `Coord3D_C16` Z uses the uint16 channel with `scale=coordinateScale`, `offset=coordinateOffset` and `invalidValue=0`. Real calculations remain explicit: Stereo mini X/Y computed from Z and the camera model, Stereo ace depth computed from disparity and its X/Y, and a validity channel only when a Stereo depth is not above zero. A Stereo intensity or color image of another size than the range gives each range pixel its nearest original number, as computed samples of the same type. Non-finite samples and samples beyond the received bytes are invalid without plugin help. Incomplete payloads keep their declared extent and only the received bytes. A format without a standard layout remains stored source bytes and reports an unsupported format instead of fabricating a display format. A bottom-up image keeps its bytes and the capture attribute `Basler.pylon.ImageOrientation`; its channels begin at the last stored row, so the image is upright. Only an image whose pixel pairs cross its rows (`Packed` with an odd width) cannot be described this way and keeps its bytes without an image. A Stereo acquisition with neither readable selected intensity nor readable family-selected geometry does not admit a frame, except that Stereo ace admits independently enabled, reported Confidence or Error components. Other actually reported readable originals are retained with an admitted frame. Fixed-buffer placement and fallback use the frame builder and publication contract. Bounded per-frame diagnostics retain the existing sequence and source-layout evidence; an unavailable interpreted component does not remove other readable originals. Source descriptor scratch reuses metadata capacity per adapter without retaining SDK sample pointers or exposing an already published frame to later metadata changes.

## SDK discovery validation

Windows library defaults come from the selected `Findpylon.cmake` installation.
Explicit finder/module paths and library overrides take precedence over a
machine-wide pylon installation; pylon 12 name defaults fill unresolved values.

Linux first searches for the pylon config package using `pylon_DIR`, standard CMake prefixes, `PYLON_ROOT`, and `/opt/pylon` (including its `share/pylon/cmake` layout). If no config package is available, it tries the SDK-provided `Findpylon.cmake`. Windows retains find-module discovery.

On macOS a single framework supplies both the build headers and the staged runtime. Without a hint, CMake uses `/Library/Frameworks/pylon.framework`, or the framework behind an already-provided, located pylon target; an unlocatable preloaded target is rejected so linking and staging cannot diverge. An explicit hint must resolve to a framework containing `Headers/PylonIncludes.h` and `pylon-targets.cmake`, or configuration fails with the rejected path; a hint inside a `.framework` bundle selects that bundle root, so a realpath under `Versions/A` stages as `pylon.framework`. A hint that disagrees with an already-provided target's framework is also a configure error. There is no fallback to another install and no search inside application bundles. Configure prints the chosen framework and its `libpylonbase` version, and the package stages that same framework. A plugin search that finds zero devices logs the pylon version, the loaded transport layers and the local IPv4 interfaces through the host log (`CameraSystem::emptyDiscoveryMessage()`), marking the layer list `unavailable` when transport-layer enumeration itself fails; core catalog refreshes log the same text through `CameraSystem::syslog()`. The interface addresses let an operator see when a GigE camera is on a different subnet from every local adapter. A failed interface query is logged as `unavailable` instead of `none`; Windows does not enumerate interfaces through this wrapper and reports `local IPv4 interfaces: none`.

Run the configure-only regression suite with Python 3 and CMake on `PATH`. It
uses Ninja when available; Linux and macOS hosts without Ninja use `make`:

```sh
python path/to/Camera/C++/Tests/test_pylon_discovery.py --work-dir build/pylon-discovery-tests
```

The synthetic SDK-layout cases cover Linux default/custom prefixes, explicit config directories, config preference over a find module, module-only SDKs, missing SDKs, Windows find modules, macOS framework targets with root and CMake-directory hints, macOS hints that miss headers or targets, and a consumer-provided SDK target. These checks do not compile vendor headers or establish native Linux/macOS or device acceptance.

## Diagnostics and calibration

The core writes nothing to the console. `CameraSystem::setLog()` sets who receives its warnings and notices; the plugin passes them to the Playground log. Without a receiver they are dropped.

The stereo calibration of `scene3DProfile()` (scale, offset, baseline, focal length, principal point) follows the region, binning and depth resolution. Every capture start reads it again from the `Disparity` component (Stereo ace) or the `Range` component (Stereo mini) at `CoordinateC`, and puts the selectors back. A change during a capture takes effect with the next start.

## Acquisition Contract

`Camera::accessFeatures()` executes short feature work under the owning recursive camera and node-map locks, reporting a connection generation to the callback. It returns false while disconnected. Callbacks must not retain node pointers, change camera lifecycle or acquire unrelated locks. The Plugin SDK v1 device in `Utility/PlaygroundAdapter/Plugin` exposes the remote node map through the SDK's declared parameters: every supported node becomes an integer, real, boolean, text or choice parameter, or a command, with its GenApi category path as the group, GenICam visibility mapped to the panel level (features the old tree never showed stay present but hidden), hex/IP/MAC representations as text editors, the direct selecting features as selectors, and the transport-layer shared marker. Integer values stay signed 64-bit. Reads and writes resolve the node by name inside `accessFeatures()`, revalidate current access, and use SDK rounding readback through the SDK's own re-read after a write; there is no implicit selector change, acquisition restart or multi-feature transaction. Paging, snapshots, revisions and selector conflicts are owned by the Plugin SDK runtime, so the plugin only posts `parameterChanged(name)` for a declared node (or a coalesced refresh for `Root`) from the camera's node callbacks; those callbacks run on pylon threads under locks and only post. The plugin's callback copies enter a fence that `close()` closes after deregistering, so a callback copy the camera already dispatched cannot reach a destroyed device. Writability is the observed GenICam access mode, never a cached flag.

`Camera::startAcquisition()` is the single acquisition entry point used by the plugin device. Single writes `AcquisitionMode=SingleFrame` and targets one frame; Live writes `AcquisitionMode=Continuous` and continues until stopped. A missing, unavailable or unwritable mode, or an `AcquisitionMode` without `SingleFrame`, refuses the action with that reason. `acquisitionCapabilities()` caches the observed Single availability without an SDK wait, so the device declares Single unavailable with that reason whenever the mode is not writable with `SingleFrame`; stopping re-observes it so a mode locked during acquisition does not leave Single unavailable. A Single request during Live is refused by the SDK as busy.

```cpp
#include "CameraSystem.h"

CameraSystem system;
Camera* camera = system.addCamera();

const auto callbackId = camera->registerGrabCallback(
    [](const Pylon::CPylonImage& image, std::size_t sequence, const CameraCaptureFacts& facts) {
        if (image.IsValid()) {
            // Own a copy before returning; the SDK reuses the buffer afterwards.
        }
    });

if (camera->open()) {
    camera->startAcquisition(CameraAcquisitionAction::Live);
}
```

Grab callbacks run on an acquisition thread. Do not update GUI objects directly from a callback. Free-run acquisition uses `GrabStrategy_LatestImageOnly` with six SDK buffers; a callback return does not release a host admission credit, and the acquisition worker never waits for consumer processing. When the consumer falls behind, pylon keeps the newest completed image and overwrites older buffered images instead of stalling acquisition. The plugin posts one parameter change per declared node event and lets the SDK merge repeated notifications and read only what somebody looks at. Deregister callbacks, stop acquisition, close the camera, and remove it from `CameraSystem` before destroying dependent consumer state.

The Plugin SDK reports a Single capture as successful only after the device delivers its frame. A successful pylon grab alone is not a delivery: if frame storage cannot be obtained, the delivered error result fails the capture with that reason and the device can be used again. Adapter delivery does not attest later host presentation.

Long-running acquisition logs a sampled worker-progress record every ten seconds and warns when a frame callback takes at least 500 ms. These diagnostics distinguish SDK receive activity from consumer/presentation backpressure without changing ordered frame delivery.

A consumer can let pylon receive straight into its own memory with `Camera::setFixedBufferHooks()`. `acquire` gives the buffers before the start, `deliver` hands over one grab result with the index of its buffer, and the buffer returns to pylon when the consumer calls the release function for that index. `releaseAll` runs after grabbing stopped and pylon gave up every buffer. pylon never writes into a buffer that the consumer still holds. Without buffers the capture starts with pylon's own buffers. The same happens when `acquire` throws or pylon refuses the buffers, and then the reason is logged.

The Playground plugin always captures this way, Single and Live, 2D and 3D. Source components on an aligned fixed capture buffer keep their original bytes and row padding in place without a plugin copy, including packed 10/12 formats, interleaved YUV422, RGB8planar planes and multipart originals. Aligned computed Stereo range samples may use free space in the same buffer; misaligned parts or samples that do not fit fall back to frame memory under the frame builder's contract. Playground may still copy a frame, for example when every buffer is in use; the plugin does not notice.

Multipart 3D buffers remain SDK-owned for the callback duration. Consumers that retain data after the callback must create their own validated representation. Blaze range diagnostics retain the SDK's readable byte count when available and distinguish the SDK-reported row stride from the stride chosen by the adapter.

Reported pylon component roles follow the original samples into their image resources: Intensity, Confidence, Range, Disparity and the Stereo ace Error map (DisparityError); an unreported or undefined role remains unspecified. The [documented Stereo ace](https://docs.baslerweb.com/pixel-format-%28stereo-ace%29) Confidence8 and Error8 maps are independently visible when their sample layout is known, including without a range or intensity component. The exact vendor Error8 code and byte span remain original; Mono8 describes its equivalent unsigned byte layout only when both Error_STA and Error8 are reported. If pylon supplies no usable Error8 layout, only the original is retained. The maps expose stored codes, without inventing physical error calibration, invalid-value flags or registration from image dimensions.

The selected native blaze `Coord3D_ABC32f` original also retains the fixed format semantics documented by [Basler](https://docs.baslerweb.com/pixel-format-%28blaze%29): Cartesian XYZ in millimeters. These are recorded in the existing capture attributes using [SFNC](https://www.emva.org/wp-content/uploads/GenICam_SFNC_v2_7.pdf#page=399) names and values `Scan3dCoordinateSystem=Cartesian` and `Scan3dDistanceUnit=Millimeter`. They describe manufacturer-guaranteed format semantics, not feature-node reads. Output mode, coordinate reference and axis scale/offset are not inferred. Every blaze capture start attempts to read all three selected-axis `Scan3dInvalidDataFlag` / `Scan3dInvalidDataValue` settings on the Range component, restoring the previous selections. Only a fully reported enabled tuple can invalidate a finite XYZ point, and only when all three stored coordinates match that tuple (as documented by Basler); a real zero X/Y with a different Z remains a measurement. Original coordinate bytes and independent intensity/confidence values remain unchanged. A disabled or unreadable marker does not use a prior capture's setting or assume a default. All-NaN coordinates are already invalid through the normal field reader. Stereo mini, scalar range, intensity and confidence originals do not receive these blaze-specific facts.

Every standard pylon 2D pixel format publishes one source component with the reported
`EPixelType` identity and the documented PFNC/GigE physical layout. Images refer to its
channels and read the stored samples directly: 8-bit Bayer keeps its mosaic pattern and
CFA positions; Bayer10/12 preserve their CFA; 10/12-bit samples keep the camera's 16-bit
words, gap-free `p` packing or two-samples-in-three-bytes `Packed` layout; YUV422 keeps
its luma and chroma channels and row padding; RGB8/12/16planar keep their three plane parts even when a later plane has no received bytes. Existing samples remain readable, missing samples are unavailable rather than zero, and the original frame extent is retained.
`Mono8signed` is published as PFNC `Mono8s` and its signed channel is readable. Row
padding, continuous packed rows and plane offsets are described in the layout rather
than rewritten. A format without a known standard layout, such as pylon's custom
`Mono1packed`, has no channels and no image; its bytes remain available as an original
component.

## Validation

The feature authority also serializes connection setup and teardown. Supplying the optional `busy` output to `accessFeatures()` selects nonwaiting admission; competing feature/lifecycle work returns false with busy set. Without that output, existing worker writes wait for their serialized turn. SDK calls inside an admitted turn retain vendor timeout behavior. Invoke the entry point from consumer command workers or the owning GUI adapter, never recursively from its callback or from a vendor lifecycle callback. The parameter mapping test describes every supported node of the pylon emulator (selected by device class, even when other devices are discoverable) and round-trips one writable feature; it skips when no emulator is installed.

Build the core against the installed SDK on every supported platform. Stereo range layout, trigger behavior, device configuration, and runtime producers require matching physical-hardware validation; a successful library build does not establish those contracts.

## Plugin SDK v1 device

`BaslerPlugin::findDevices()` enumerates through the pylon transport-layer factory and returns copied identities. The device id is model name and serial number (`<model> #<serial>`, or the serial alone when the model is missing) whenever a serial is present. Without a serial (absent, empty or pylon's `N/A` unavailable-property marker), a valid non-zero, non-broadcast MAC address in colon, hyphen, dotted or plain 12-hex form becomes `mac:<aa:bb:cc:dd:ee:ff>` in normalized lowercase colon form, so the id does not change with the IP address; otherwise the pylon full name remains the fallback. Unavailable pylon properties are treated as missing in the id, display name and details instead of exposing `N/A`. The display name is the friendly name, falling back to the model, and `exclusiveKey` stays `cameraKey(serial)` when a serial is present, so no other plugin can open the same camera; a camera without a serial keeps the SDK's native arbitration. If one search returns the same device id twice, the first device is kept and the later duplicate is ignored with a warning, so opening that id cannot redirect `_found` to the other device. The first search after startup retries empty enumerations once per second for up to 10 s so cameras that appear late are found, and it ends early on `searchCancelled()`; later searches enumerate once. `BaslerDevice::open()` opens the copied enumeration identity, declares every supported remote feature, then registers the grab, node and removal callbacks. `start(Single)` writes `AcquisitionMode=SingleFrame` and returns; the SDK waits for the delivered frame outside the device thread, so parameters, commands (including a software trigger) and stop work during Single and Live. An incompletely grabbed 2D image is delivered like any other: it keeps its size. Its capture attributes are `incomplete` (true), `receivedBytes` (`GetPayloadSize()`) and `expectedBytes` (`GetImageSize()`; absent when chunk data follows the image), the log tells the reason of pylon, and `CameraRuntimeDiagnostics` counts it as delivered and as failed. pylon tells how many bytes arrived, not which ones. The image can be read up to that number of bytes, but bytes can also be missing before it, and those cannot be told apart. This is the meaning that "Incomplete and assumed samples" of the Plugin SDK guide gives `incomplete` for all plugins: such an image is there to be looked at, and a consumer that needs confirmed measurements checks the attribute first. Chunk values of such a result are not read. A failed result without an image, which every failed multipart result is, or an unavailable multipart container is reported through `frameFailed()` with the native reason. Live counts each such frame and continues; Single reports its one failed result after native cleanup instead of also emitting a generic completion error. Receive timeouts without a returned frame remain diagnostic-only. Producer failure logging stays sampled, and actual host admission is accounted separately from a successfully received SDK result. A grab worker that ends without a source completion reports `captureFailed()` with its reason, and a physical removal reports `deviceLost()`; neither is reported for a requested stop or a completed Single. Only `AcquisitionMode` is written by capture starts, and a changed value is logged at INFO. Single is never emulated by stopping a continuous stream.

## Installed consumer SDK plugin build

Build the plugin project using this repository, an installed Plugin
SDK with the original-sample frame types in Requirements above, and the pylon SDK. Verify the SDK’s GraphicsEngine contract rather than relying on its numeric 1.0 version alone. No Playground checkout, consumer source tree or Qt
kit is needed for this plugin build. Separate vendor tools may have their
own requirements. The plugin switch enables its
adapter and vendor SDK implementation; no widget or theme installation
is pulled into the package.

```sh
cmake -S C++ -B build/plugin -DCMAKE_PREFIX_PATH="<PluginSDK>" -DCMAKE_CONFIGURATION_TYPES=Release -DCMAKE_BUILD_TYPE=Release -DCAMERA_BUILD_PLAYGROUND_PLUGIN=ON -DCAMERA_BUILD_TESTS=ON
cmake --build build/plugin --config Release --parallel 4
ctest --test-dir build/plugin -C Release --output-on-failure
cmake --build build/plugin --config Release --target CameraPluginPackage
```

Supply the existing vendor SDK options when it is not in the documented default
location. The generated package is `build/plugin/packages/Release/plugins/<id>/current`
on multi-configuration generators and retains the module-owned runtime layout.
It includes the manifest, icon and SDK identity. Building the default targets
already stages the package. Use a fresh build directory or explicitly update
`PlaygroundPluginSDK_DIR` when selecting another SDK. The tests in this
repository build and run against the installed SDK alone, offscreen and
without hardware; the parameter mapping and acquisition start tests use the pylon camera emulator
(`PYLON_CAMEMU`, set by CTest) when the vendor SDK provides it. Without one, CTest
reports them as skipped; an emulator that is found but does not open is a failure. This Release software gate does not establish physical-device,
Debug or cross-platform acceptance.
Set `CMAKE_BUILD_TYPE=Release` for a single-configuration generator. The staged
package links no Qt Widgets, `Playground::UI` (DesignSystem) library or OpenGL; check
its binaries with `otool -L` on macOS, `readelf -d` on Linux or `dumpbin` on
Windows.
