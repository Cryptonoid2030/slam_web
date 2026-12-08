# D435 RGB-D-only SLAM in the browser

Leave **Use iPhone IMU** unchecked. This selects the separately compiled visual-only
Modelica kernel. It first checks the original descriptor registration. When that relative fit refuses a frame, it selects normalized patch tracks, replenishes tracks from FAST corners, and registers their measured depth. Localization runs once per frame; the complete localization result is not retained across a second invocation and feature-buffer replacement. It retains
SLAM Lab's native feature selection, depth verification, keyframe catalog, loop
verification, pose graph and map publication. There is no inertial propagation,
accelerometer/gyro input, gravity compensation, bias estimation or constant-velocity
extrapolation in this mode. Unusable images hold the last pose until a matching view
returns; a rejected visual-state proposal commits only a validated acquisition-time receipt, retaining the pose, map, references and graph. This prevents a clock mismatch from disabling later frames. Images without usable geometry cannot reveal the camera’s motion.

The Python sender only captures, aligns and transports camera measurements. Use
`--slam`, not the legacy `--track` path, for browser-owned estimation. No Open3D is
needed. SDK depth is stereo depth; RGB is JPEG encoded for transport.

## Run D435-only mode

Connect the camera over USB 3 and close RealSense Viewer. In three terminals, from
the fork root:

```powershell
npm run live -- --host=127.0.0.1 --port=8788
```

```powershell
npm run dev -- --host 127.0.0.1 --port 5174 --strictPort
```

```powershell
py -3.12 live/realsense-preview.py --slam --fps 30
```

Open [SLAM Lab](http://127.0.0.1:5174/?source=d435&live=ws://127.0.0.1:8788/runner).
In **Live sensors**, select **RealSense D435**, leave **Use iPhone IMU** unchecked,
select **424 × 240** and the **0.1 s (up to 10 fps)** interval, then **Start live capture**. The visual kernel currently supports
this resolution. Check **Estimator diagnostics** for **RGB-D only** and use the main
**Loop closures** panel. Refresh the page after updating native assets. Completed SLAM FPS depends on the CPU. Camera-only capture keeps the newest pending image instead of accumulating old frames, preserves elapsed timestamps, and performs timing-only native steps across gaps without motion extrapolation. Live processing does not sleep to the simulator clock. The optional measured-IMU path retains its ordered measurement queue.

**Show fresh camera preview** displays the newest decoded RGB/depth separately from estimation. It has no delayed feature overlays. Switch it off to inspect features on their corresponding processed SLAM frames. Live status reports preview FPS, preview age, processed-frame age, superseded images and pending queue size. A higher sender rate improves preview cadence but does not force the estimator to that rate.

For a test, start with an unobstructed textured scene and valid depth. Move a short
distance, return to the same viewpoint after several seconds, and inspect accepted
loop constraints. A closure must pass the native geometric checks; walking a circle
alone does not guarantee one. The live status distinguishes failure to establish tracking from a tracked trajectory without loops. If it stays at one keyframe and zero visual updates, stop capture and restart while holding a clear, textured view steady. A zero loop count alone does not diagnose the failure.

Physical trajectory accuracy still needs a recorded
camera test with a known path or ground truth.

## Native build and validation

The visual assets live in `public/vendor/slam-visual` and are installed locally.
They are ignored by Git, as are the existing native assets. The source preparation
script creates a separate snapshot and leaves the original measured-IMU kernel intact.
Use Rumoca commit `278475ff0d39f648f7b98c76abdc4da9a712ee62` and its
`native_step` exporter to regenerate them:

```text
node scripts/prepare-visual-native-source.mjs <temporary-source-directory>
native_step <temporary-source-directory>/visual.mo D435VisualStep 1 134217728 1171914752 <temporary-export-directory> --carried-state
node scripts/publish-visual-native.mjs <temporary-export-directory> <temporary-source-directory>/visual.mo public/vendor/slam-visual
npx vitest run tests/visual-camera-input.test.ts tests/visual-native-registration.test.ts
```

Publishing checks that the visual step and the existing 424 × 240 initializer share
the exact carried-state schema. Legacy velocity/bias storage remains for native
state compatibility; it carries no inertial measurement or inertial prediction.

## Optional measured iPhone IMU

To use measured iPhone IMU, follow the steps below with **Use iPhone IMU** checked.

The Windows sender streams the D435's color and depth to the main SLAM Lab app. The iPhone
provides Core Motion samples over Wi-Fi. The native estimator builds the map in the browser.
Three.js displays the result.

1. Connect the D435 to Windows over USB 3. Mount the iPhone rigidly to the camera. Aim the
   iPhone's rear camera and D435 in the same direction. Viewed from the iPhone screen, put the
   phone's right edge up so its device +X points toward the top of the D435 image. Keep the
   devices close together. The existing axis conversion assumes this orientation and the
   estimator currently assumes zero offset between their centers.
2. From the fork root, install the dependencies. The main app needs the native image SLAM
   programs, which the standalone depth preview can run without.

   ```powershell
   npm ci
   git submodule update --init
   $env:SLAM_NATIVE_CACHE_ROOT = Join-Path $env:TEMP 'slam-web-phone/native'
   npm run assets
   py -3.12 -m pip install pyrealsense2 numpy websocket-client Pillow
   ```

3. Stop the old preview relay and sender if they are running. Start the updated relay, browser
   app and sender in three PowerShell windows from the fork root.

   ```powershell
   npm run live -- --host=0.0.0.0 --port=8788
   ```

   ```powershell
   npm run dev -- --host 127.0.0.1 --port 5174 --strictPort
   ```

   ```powershell
   py -3.12 live/realsense-preview.py --slam
   ```

4. Open [SLAM Lab](http://127.0.0.1:5174/?source=d435&live=ws://127.0.0.1:8788/runner) on
   the PC. In **Live sensors**
   choose **D435 color and depth + iPhone IMU**, pick **640 × 480** and click **Start live capture**.
5. On the same Wi-Fi, open the installed [SlamCapture app](../../ios/README.md) and enter the PC's
   LAN IP followed by `:8788`. Start streaming and keep the rig still for initialization.
   Use a signed iOS build. A build of the updated app skips sending iPhone images in this mode.
   With the original app the relay discards its image packets and accepts its IMU.

The camera sender timestamps each frameset when Windows receives it. The relay estimates a
fixed phone-to-PC clock offset from the first 12 IMU batches and waits for a covering IMU sample
before forwarding each frame. USB and Wi-Fi delay still affect alignment. A measured
correction can be passed to the sender as `--time-shift-ms`. The relay and browser must be
restarted for a clean test after swapping devices. Calibrate the relative rotation, translation
and time offset before relying on map accuracy, and move slowly during the first test.

Use `--record d435-rgbd.bag` on the sender to save the SDK color and Z16 depth streams before
alignment and JPEG encoding. The browser input uses the existing Core Motion device-motion
stream. It contains processed acceleration and rotation rate. Raw independent IMU samples
require a separate capture path.
