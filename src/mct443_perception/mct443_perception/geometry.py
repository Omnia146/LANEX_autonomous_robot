"""Camera -> ground-plane geometry shared by the perception nodes."""
import numpy as np


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def pixel_rays(K, width, height, step):
    """Unit-depth rays (optical frame, z=1) for a pixel grid subsampled by `step`."""
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    us = np.arange(step // 2, width, step)
    vs = np.arange(step // 2, height, step)
    uu, vv = np.meshgrid(us, vs)
    rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, dtype=float)], axis=-1)
    return rays, us, vs


def ground_lut(K, width, height, step, R, t, max_dist=3.0):
    """Ground-plane (z=0 of the base frame) X,Y for each subsampled pixel; NaN above horizon."""
    rays, us, vs = pixel_rays(K, width, height, step)
    d = rays @ R.T                       # ray directions in base frame
    with np.errstate(divide='ignore', invalid='ignore'):
        s = -t[2] / d[..., 2]
    gx = t[0] + s * d[..., 0]
    gy = t[1] + s * d[..., 1]
    bad = (d[..., 2] >= -1e-4) | (s <= 0) | (np.hypot(gx, gy) > max_dist)
    gx[bad] = np.nan
    gy[bad] = np.nan
    return gx, gy, us, vs


# --- sensor_msgs/Image <-> numpy without cv_bridge (cv_bridge's binary breaks when a
#     pip NumPy 2.x shadows the system NumPy 1.x, which is common on dev laptops) ---
_CH = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1, '32FC1': 1, '16UC1': 1}
_DT = {'32FC1': np.float32, '16UC1': np.uint16}


def image_to_numpy(msg):
    ch = _CH.get(msg.encoding)
    if ch is None:
        raise ValueError(f'unsupported encoding {msg.encoding}')
    dt = np.dtype(_DT.get(msg.encoding, np.uint8))
    if msg.is_bigendian:
        dt = dt.newbyteorder('>')
    row = msg.step // dt.itemsize
    arr = np.frombuffer(bytes(msg.data), dtype=dt).reshape(msg.height, row)[:, :msg.width * ch]
    return arr.reshape(msg.height, msg.width, ch) if ch > 1 else arr.reshape(msg.height, msg.width)


def to_bgr(msg):
    import cv2
    a = image_to_numpy(msg)
    conv = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR,
            'mono8': cv2.COLOR_GRAY2BGR}.get(msg.encoding)
    return cv2.cvtColor(a, conv) if conv is not None else a.copy()


def bgr_to_msg(img, header):
    from sensor_msgs.msg import Image
    m = Image()
    m.header = header
    m.height, m.width = img.shape[:2]
    m.encoding = 'bgr8'
    m.step = m.width * 3
    m.data = np.ascontiguousarray(img).tobytes()
    return m
