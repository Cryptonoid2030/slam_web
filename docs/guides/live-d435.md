# Live RealSense D435 preview on Windows

[Run D435-only SLAM in the browser, with optional measured iPhone IMU](live-d435-slam.md).

For browser-owned pose estimation and loop closure, use that guide and the `--slam` sender.
The `--track` instructions below describe the separate legacy Python/Open3D room-scan path.

## World View and Trajectory in SLAM Lab

With the relay running, install Open3D and start the sender in tracking mode:

```powershell
py -3.12 -m pip install open3d opencv-python-headless
py -3.12 live/realsense-preview.py --track
```

Open [SLAM Lab](http://127.0.0.1:5174/?source=d435-preview&live=ws://127.0.0.1:8788/runner).
In **Live sensors**, choose **D435 room scan (legacy)**, leave **Use iPhone IMU** off and click
**Start live capture**. World View shows the current depth cloud and Trajectory shows the
path estimated from successive color and depth frames. Move slowly through a scene with
visible texture and geometry. This mode estimates incremental motion and can drift.

To switch to the iPhone IMU, stop live capture and stop the sender with Ctrl+C. Check
**Use iPhone IMU**, run the sender again with `--slam` in place of `--track`, and follow
the [phone connection steps](live-d435-slam.md).

## Test loop closure with the D435

Start the sender with `--track` and leave **Use iPhone IMU** off. Walk a slow loop and
aim the D435 at the starting view again. Use a room with distinctive texture and at
least eight keyframes between visits. **Live sensors** shows the committed loop count.
The sender logs the matched keyframe and the Trajectory panel redraws the corrected path.
Room scan accumulation pauses after a closure. You can save the existing scan or start
a new one in the corrected coordinates.

## Fly in a scanned room

1. Place the D435 at the intended drone spawn location, hold it level with the camera upright, and
   point it in the desired starting direction. Measure its height above the floor.
2. Start the sender with `--track` and start D435 live capture with **Use iPhone IMU** off.
   Enter the initial camera height in **Live sensors**, then click **Start room scan**.
3. Move slowly and scan the floor, walls and furniture from several angles. Keep enough previously
   seen surfaces in view for tracking. If tracking is lost, save what you have or restart the sender
   for a new scan. A new sender starts a new coordinate system.
4. Click **Save and fly room**, then **Run**. Use the existing manual flight controls. The simulated
   drone's RGB, depth and IMU are generated in the browser. Use **Environment → Scanned Room** to
   reopen the last scan on this browser and origin.

The saved room contains occupied 8 cm cells. Gaps and pose drift carry into the environment.
The scan stays in browser storage and the next saved scan replaces it. Contact with occupied
surfaces pauses the simulator. Press Reset to restart at the spawn point.

## Standalone depth preview

Connect the D435 with a USB 3 data cable. This path renders one depth frame at a time in the
SLAM Lab relay viewer. Points are in camera coordinates. An accumulated world map needs a
pose for every frame, which the plain D435 does not provide. Use a dedicated relay on port 8788
so the D435 sender and the browser's iPhone SLAM runner never compete for the same connection.

From the root of the fork, with Node 22 or newer and 64-bit Python 3.12, run:

```powershell
npm ci --ignore-scripts
py -3.12 -m pip install pyrealsense2 numpy websocket-client
npm run live -- --host=127.0.0.1 --port=8788
```

In a second terminal, from the same directory:

```powershell
py -3.12 live/realsense-preview.py --record d435-depth.bag
```

Open [D435 depth preview](http://127.0.0.1:8788/view.html?source=d435). Press Ctrl+C in the
sender terminal to finish the recording. Omit `--record` for preview only. Choose a new file
name for each recording. The SDK records its original Z16 depth stream and metadata before
the sender converts any points. Z16 is the camera's computed stereo depth. The preview
publishes up to 10 frames per second and samples up to 40,000 points per frame for display.
