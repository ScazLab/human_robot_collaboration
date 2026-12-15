#!/usr/bin/env python
"""Synthetic hand-camera test of the two perception systems of the HRC model set paper.

Renders two scenes with a pinhole camera (Baxter hand-camera resolution, 640x400):
  * left hand camera: four 5 cm ArUco markers (original ArUco dictionary, the markers glued on
    the flatpack parts: 17 left_leg, 21 top, 24 central_frame, 26 right_leg) on white labels,
    at known 3D poses (some rotated / tilted);
  * right hand camera: the three coloured objects of modular_furniture.launch's objects_db
    (blue screws_box, green brackets_box, dark red screwdriver), lying parallel to the image plane.
Publishes image + camera_info, listens to /baxter_aruco_left/markers (aruco_ros) and
/hsv_detector/objects (CartesianEstimatorHSV) and compares ids and 3D positions with the
ground truth. Exit code 0 when every object of the main scenes is found with a 3D position error
below TOL_REL of its distance to the camera. A range sweep (one marker at 0.30-0.60 m) is only
reported: with 640x400 images aruco_ros stops detecting 5 cm markers beyond about 0.45 m.

Usage: synthetic_camera.py <output json>
"""
import colorsys
import json
import math
import os
import sys

import numpy as np
import rospy
from aruco_msgs.msg import MarkerArray
from sensor_msgs.msg import CameraInfo, Image

W, H = 640, 400
FX = FY = 405.0
CX, CY = 320.0, 200.0
TOL_REL = 0.03        # pass threshold: 3D position error / distance to the camera
SUPERSAMPLE = 3


def rot(yaw_deg, tilt_deg):
    """Rotation of the object plane: tilt about the camera x axis, then yaw about the optical axis."""
    y, t = math.radians(yaw_deg), math.radians(tilt_deg)
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    rx = np.array([[1, 0, 0], [0, math.cos(t), -math.sin(t)], [0, math.sin(t), math.cos(t)]])
    return rz.dot(rx)


def aruco_cells(marker_id):
    """7x7 cell pattern of ArUco (v1) marker `marker_id`, as FiducidalMarkers::createMarkerImage."""
    codes = [0x10, 0x17, 0x09, 0x0e]
    cells = np.zeros((7, 7))
    for y in range(5):
        val = codes[(marker_id >> 2 * (4 - y)) & 3]
        for x in range(5):
            cells[y + 1, x + 1] = 1.0 if (val >> (4 - x)) & 1 else 0.0
    return cells


def hsv_to_bgr(h, s, v):
    """OpenCV HSV (H 0-180, S/V 0-255) to a BGR float triple."""
    r, g, b = colorsys.hsv_to_rgb(h / 180.0, s / 255.0, v / 255.0)
    return np.array([b, g, r]) * 255.0


def render(objects, background):
    """objects: list of (center t, rotation R, half sizes (a, b), texture fn(u, v) -> BGR or None)."""
    ss = SUPERSAMPLE
    us = (np.arange(W * ss) + 0.5) / ss - 0.5
    vs = (np.arange(H * ss) + 0.5) / ss - 0.5
    uu, vv = np.meshgrid(us, vs)
    d = np.dstack([(uu - CX) / FX, (vv - CY) / FY, np.ones_like(uu)])  # numpy 1.8: no np.stack
    img = np.ones(uu.shape + (3,)) * np.array(background, dtype=float)
    depth = np.full(uu.shape, np.inf)
    for t, rmat, half, tex in objects:
        t = np.asarray(t, dtype=float)
        n = rmat[:, 2]
        s = n.dot(t) / d.dot(n)
        p = d * s[..., None] - t
        a = p.dot(rmat[:, 0]) / half[0]
        b = p.dot(rmat[:, 1]) / half[1]
        inside = (np.abs(a) <= 1) & (np.abs(b) <= 1) & (s > 0) & (s < depth)
        if not inside.any():
            continue
        img[inside] = tex(a[inside], b[inside])
        depth[inside] = s[inside]
    img = img.reshape(H, ss, W, ss, 3).mean(axis=(1, 3))
    return np.clip(np.round(img), 0, 255).astype(np.uint8)


def marker_texture(marker_id, label_cells=9.0):
    cells = aruco_cells(marker_id)

    def tex(a, b):
        # a, b in [-1, 1] over the white label (label_cells wide); the marker is the central 7 cells
        cx = (a + 1) / 2 * label_cells - (label_cells - 7) / 2
        cy = (b + 1) / 2 * label_cells - (label_cells - 7) / 2
        out = np.ones(a.shape + (3,)) * 245.0
        m = (cx >= 0) & (cx < 7) & (cy >= 0) & (cy < 7)
        val = cells[np.clip(cy[m].astype(int), 0, 6), np.clip(cx[m].astype(int), 0, 6)]
        out[m] = (val * 245.0)[:, None]
        return out
    return tex


def flat_texture(bgr):
    return lambda a, b: np.ones(a.shape + (3,)) * bgr


MARKER_SIZE = 0.05   # black square side, as markerSize in baxter_aruco.launch
ARUCO_SCENE = [  # id, name, centre (camera frame, m), yaw deg, tilt deg
    (17, 'left_leg', (-0.10, -0.05, 0.40), 0.0, 0.0),
    (21, 'top', (0.09, -0.06, 0.42), 15.0, 0.0),
    (24, 'central_frame', (-0.06, 0.08, 0.38), 30.0, 0.0),
    (26, 'right_leg', (0.11, 0.07, 0.40), -10.0, 20.0),
]
HSV_SCENE = [  # id, name, size (m), HSV colour (OpenCV scale), centre, yaw deg
    (1, 'screwdriver', (0.099, 0.030), (175, 118, 38), (0.00, -0.08, 0.45), 35.0),
    (2, 'screws_box', (0.111, 0.111), (105, 168, 108), (-0.10, 0.03, 0.50), 0.0),
    (3, 'brackets_box', (0.111, 0.111), (65, 163, 58), (0.11, 0.04, 0.55), 20.0),
]


def save_ppm(path, img):
    """Write a BGR uint8 image as binary PPM (no OpenCV needed)."""
    with open(path, 'wb') as f:
        f.write(b'P6 %d %d 255\n' % (img.shape[1], img.shape[0]))
        f.write(img[:, :, ::-1].tostring())


def camera_info(frame):
    msg = CameraInfo()
    msg.header.frame_id = frame
    msg.width, msg.height = W, H
    msg.distortion_model = 'plumb_bob'
    msg.D = [0.0] * 5
    msg.K = [FX, 0, CX, 0, FY, CY, 0, 0, 1]
    msg.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]
    msg.P = [FX, 0, CX, 0, 0, FY, CY, 0, 0, 0, 1, 0]
    return msg


def image_msg(img, frame):
    msg = Image()
    msg.header.frame_id = frame
    msg.height, msg.width = img.shape[:2]
    msg.encoding = 'bgr8'
    msg.step = msg.width * 3
    msg.data = img.tostring()
    return msg


SWEEP_ID = 26
SWEEP_Z = [0.30, 0.35, 0.40, 0.45, 0.50, 0.55, 0.60]


def compare(name, truth, markers):
    """truth: dict id -> (name, centre). Returns (rows, ok)."""
    found = {}
    for m in markers:
        p = m.pose.pose.position
        found[m.id] = (p.x, p.y, p.z)
    rows, ok = [], True
    for mid in sorted(truth):
        obj_name, centre = truth[mid]
        if mid not in found:
            rows.append({'detector': name, 'id': mid, 'name': obj_name, 'found': False})
            print('[perception] %-5s id %3d %-14s NOT DETECTED' % (name, mid, obj_name))
            ok = False
            continue
        err = float(np.linalg.norm(np.array(found[mid]) - np.array(centre)))
        rel = err / float(np.linalg.norm(centre))
        ok = ok and rel <= TOL_REL
        rows.append({'detector': name, 'id': mid, 'name': obj_name, 'found': True,
                     'truth': list(centre), 'estimate': list(found[mid]), 'error_m': err,
                     'error_rel': rel})
        print('[perception] %-5s id %3d %-14s truth (%+.3f %+.3f %.3f)  est (%+.4f %+.4f %.4f)  err %4.1f mm (%.1f%%)'
              % ((name, mid, obj_name) + tuple(centre) + tuple(found[mid]) + (1000 * err, 100 * rel)))
    extra = sorted(set(found) - set(truth))
    if extra:
        print('[perception] %-5s unexpected ids: %s' % (name, extra))
        ok = False
    return rows, ok


def aruco_image(scene):
    objs = []
    half = MARKER_SIZE * 9.0 / 7.0 / 2   # white label of 9 cells around the 7-cell marker
    for mid, _name, centre, yaw, tilt in scene:
        objs.append((centre, rot(yaw, tilt), (half, half), marker_texture(mid)))
    return image_msg(render(objs, (150, 150, 150)), 'left_hand_camera')


def hsv_image(scene):
    objs = []
    for _mid, _name, size, hsv, centre, yaw in scene:
        objs.append((centre, rot(yaw, 0.0), (size[0] / 2, size[1] / 2), flat_texture(hsv_to_bgr(*hsv))))
    return image_msg(render(objs, (200, 200, 200)), 'right_hand_camera')


class Cameras(object):
    def __init__(self):
        self.last = {}
        rospy.Subscriber('/baxter_aruco_left/markers', MarkerArray, self._cb, 'aruco')
        rospy.Subscriber('/hsv_detector/objects', MarkerArray, self._cb, 'hsv')
        self.pubs = {}
        for side in ('left', 'right'):
            base = '/cameras/%s_hand_camera/' % side
            self.pubs[side] = (rospy.Publisher(base + 'image', Image, queue_size=1),
                               rospy.Publisher(base + 'camera_info', CameraInfo, queue_size=1, latch=True))
            self.pubs[side][1].publish(camera_info('%s_hand_camera' % side))

    def _cb(self, msg, key):
        self.last[key] = msg

    def show(self, imgs, min_s, max_s):
        """Publish the images at 10 Hz; return the detections received after min_s seconds."""
        rate = rospy.Rate(10)
        t0 = rospy.get_time()
        while not rospy.is_shutdown() and rospy.get_time() - t0 < max_s:
            if rospy.get_time() - t0 < min_s:
                self.last = {}
            for side, msg in imgs.items():
                msg.header.stamp = rospy.Time.now()
                self.pubs[side][0].publish(msg)
            if rospy.get_time() - t0 > min_s + 1.0 and all(
                    k in self.last and self.last[k].markers for k in ('aruco', 'hsv')):
                break
            rate.sleep()
        return dict((k, v.markers) for k, v in self.last.items())


def main():
    out_json = sys.argv[1]
    out_dir = os.path.dirname(os.path.abspath(out_json))
    rospy.init_node('synthetic_camera')
    cams = Cameras()
    imgs = {'left': aruco_image(ARUCO_SCENE), 'right': hsv_image(HSV_SCENE)}
    for side, name in (('left', 'left_hand_camera_aruco.ppm'), ('right', 'right_hand_camera_hsv.ppm')):
        save_ppm(os.path.join(out_dir, name),
                 np.frombuffer(imgs[side].data, np.uint8).reshape(H, W, 3))

    print('[perception] main scenes: 4 ArUco markers (left hand camera), 3 HSV objects (right hand camera)')
    det = cams.show(imgs, 6.0, 25.0)
    rows_a, ok_a = compare('aruco', dict((m[0], (m[1], m[2])) for m in ARUCO_SCENE), det.get('aruco', []))
    rows_h, ok_h = compare('hsv', dict((o[0], (o[1], o[4])) for o in HSV_SCENE), det.get('hsv', []))

    print('[perception] range sweep (reported only): ArUco id %d facing the camera at increasing distance'
          % SWEEP_ID)
    sweep = []
    for z in SWEEP_Z:
        scene = [(SWEEP_ID, 'sweep_%.2f' % z, (0.02, 0.01, z), 0.0, 0.0)]
        det = cams.show({'left': aruco_image(scene)}, 2.0, 5.0)
        rows, _ok = compare('aruco', {SWEEP_ID: (scene[0][1], scene[0][2])}, det.get('aruco', []))
        rows[0]['marker_px'] = MARKER_SIZE * FX / z
        sweep += rows

    with open(out_json, 'w') as f:
        json.dump({'tolerance_rel': TOL_REL, 'camera': {'fx': FX, 'fy': FY, 'cx': CX, 'cy': CY, 'w': W, 'h': H},
                   'results': rows_a + rows_h, 'aruco_range_sweep': sweep}, f, indent=1)
    found_z = [r['truth'][2] for r in sweep if r['found']]
    print('[perception] range sweep: detected at %s m (marker %.0f-%.0f px wide)'
          % (', '.join('%.2f' % z for z in found_z) or 'none',
             MARKER_SIZE * FX / SWEEP_Z[-1], MARKER_SIZE * FX / SWEEP_Z[0]))
    print('[perception] aruco: %s  hsv: %s  (tolerance %.0f%% of the distance)'
          % ('PASS' if ok_a else 'FAIL', 'PASS' if ok_h else 'FAIL', TOL_REL * 100))
    sys.exit(0 if ok_a and ok_h else 1)


if __name__ == '__main__':
    main()
