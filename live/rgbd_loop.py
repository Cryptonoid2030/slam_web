"""RGB-D loop detection and pose graph correction for the D435 sender."""
import cv2
import numpy as np


class LoopTracker:
    def __init__(self, o3d):
        self.registration = o3d.pipelines.registration
        self.graph = self.registration.PoseGraph()
        self.orb = cv2.ORB_create(1000)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.frames = []
        self.appearances = []
        self.loops = 0
        self.candidates_checked = 0
        self.rejections = {}
        self.last_loop = -100

    def appearance(self, color):
        gray = cv2.cvtColor(color, cv2.COLOR_RGB2GRAY)
        thumbnail = cv2.resize(gray, (16, 12), interpolation=cv2.INTER_AREA).astype(np.float32).ravel()
        thumbnail -= thumbnail.mean()
        return thumbnail / max(float(np.linalg.norm(thumbnail)), 1.0)

    def features(self, color, depth, units, camera):
        keys, descriptors = self.orb.detectAndCompute(
            cv2.cvtColor(color, cv2.COLOR_RGB2GRAY), None)
        pixels = np.asarray([key.pt for key in keys], dtype=np.float32).reshape(-1, 2)
        if descriptors is None:
            return pixels, np.empty((0, 3)), None
        x, y = np.rint(pixels).astype(int).T
        x = np.clip(x, 0, depth.shape[1] - 1)
        y = np.clip(y, 0, depth.shape[0] - 1)
        z = depth[y, x] * units
        xyz = np.column_stack(((pixels[:, 0] - camera[0, 2]) * z / camera[0, 0],
                               (pixels[:, 1] - camera[1, 2]) * z / camera[1, 1], z))
        return pixels, xyz, descriptors

    def reject(self, reason):
        self.rejections[reason] = self.rejections.get(reason, 0) + 1
        return None

    def match(self, earlier, current, camera):
        _, source, descriptors = earlier
        pixels, target, target_descriptors = current
        if descriptors is None or target_descriptors is None or len(target_descriptors) < 2:
            return self.reject("missing descriptors")
        matches = {}
        for pair in self.matcher.knnMatch(descriptors, target_descriptors, k=2):
            if len(pair) != 2:
                continue
            best, second = pair
            if best.distance < .75 * second.distance and .2 < source[best.queryIdx, 2] < 4:
                if best.trainIdx not in matches or best.distance < matches[best.trainIdx].distance:
                    matches[best.trainIdx] = best
        if len(matches) < 20:
            return self.reject("too few feature matches")
        a = source[[m.queryIdx for m in matches.values()]]
        b = pixels[list(matches)]
        success, rotation, translation, inliers = cv2.solvePnPRansac(
            a, b, camera, None, iterationsCount=120, reprojectionError=2.5)
        if not success or inliers is None or len(inliers) < max(16, .45 * len(a)):
            return self.reject("pose verification failed")
        rotation = cv2.Rodrigues(rotation)[0]
        ids = inliers.ravel()
        measured = target[list(matches)][ids]
        predicted = a[ids] @ rotation.T + translation.ravel()
        verified = (measured[:, 2] > .2) & (measured[:, 2] < 4)
        verified &= np.linalg.norm(measured - predicted, axis=1) < .08
        if verified.sum() < max(14, .6 * len(ids)):
            return self.reject("depth agreement failed")
        spread = np.ptp(b[ids][verified], axis=0)
        if min(spread) < 45:
            return self.reject("matches too concentrated")
        transform = np.eye(4)
        transform[:3, :3] = rotation
        transform[:3, 3] = translation.ravel()
        return int(verified.sum()), transform

    def update(self, color, depth, units, camera, pose):
        reg = self.registration
        index = len(self.frames)
        if index:
            relative = np.linalg.inv(pose) @ self.graph.nodes[-1].pose
            if np.linalg.norm(relative[:3, 3]) < .18 and np.trace(relative[:3, :3]) > 2.96:
                return pose, None
            self.graph.edges.append(reg.PoseGraphEdge(index - 1, index, relative, np.eye(6)))
        current = self.features(color, depth, units, camera)
        self.frames.append(current)
        appearance = self.appearance(color)
        self.appearances.append(appearance)
        self.graph.nodes.append(reg.PoseGraphNode(pose))
        if index - self.last_loop < 8:
            return pose, None
        eligible = range(index - 7)
        by_appearance = sorted(
            (i for i in eligible if self.frames[i][2] is not None),
            key=lambda i: float(self.appearances[i] @ appearance), reverse=True)
        shortlist = [0] if index >= 8 and self.frames[0][2] is not None else []
        shortlist.extend(i for i in by_appearance if i != 0)
        shortlist = shortlist[:8]
        best = None
        camera_from_world = np.linalg.inv(pose)
        for earlier in shortlist:
            self.candidates_checked += 1
            match = self.match(self.frames[earlier], current, camera)
            if match is None:
                continue
            support, transform = match
            predicted = camera_from_world @ self.graph.nodes[earlier].pose
            correction = transform @ np.linalg.inv(predicted)
            angle = np.arccos(np.clip((np.trace(correction[:3, :3]) - 1) / 2, -1, 1))
            if np.linalg.norm(correction[:3, 3]) > .75 or angle > np.deg2rad(25):
                self.reject("closure correction exceeds drift limit")
                continue
            if best is None or support > best[0]:
                best = (support, transform, earlier)
        if best is None:
            return pose, None
        _, transform, earlier = best
        edge = reg.PoseGraphEdge(earlier, index, transform, np.eye(6) * 4, True)
        self.graph.edges.append(edge)
        reg.global_optimization(
            self.graph, reg.GlobalOptimizationLevenbergMarquardt(),
            reg.GlobalOptimizationConvergenceCriteria(),
            # Geometry checks use 8 cm point residuals. The graph starts from drifted
            # poses, so give verified closures room to correct larger pose residuals.
            reg.GlobalOptimizationOption(max_correspondence_distance=.08,
                                         preference_loop_closure=64.0, reference_node=0))
        if not any(e.source_node_id == earlier and e.target_node_id == index and e.uncertain
                   for e in self.graph.edges):
            self.reject("pose graph pruned closure")
            return np.asarray(self.graph.nodes[-1].pose).copy(), None
        self.loops += 1
        self.last_loop = index
        return np.asarray(self.graph.nodes[-1].pose).copy(), earlier


def position(pose):
    x, y, z = pose[:3, 3]
    return [float(z), float(-x), float(-y)]
