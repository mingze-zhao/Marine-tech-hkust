"""Check native configured rays against matched, valid live Gazebo / Water Linked packets."""
import json
import sys
import time
from threading import Lock

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import PointCloud
from waterlinked_a50_ros_driver.msg import DVL


def native_rows(settings):
    cfg = cv2.FileStorage(settings, cv2.FILE_STORAGE_READ)
    a = cfg.getNode("alpha").mat().flatten().astype(float)
    b = cfg.getNode("beta").mat().flatten().astype(float)
    cfg.release()
    # DVLGroPreIntegration::SetBeamOrientation, mirrored in its constructor.
    return np.column_stack(([-1, -1, 1, 1] * np.cos(b) * np.cos(a),
                            [1, -1, -1, 1] * np.sin(b) * np.cos(a), np.sin(a)))


def verify(settings, count=10):
    native = native_rows(settings)
    clouds, packets, checks, errors = {}, {}, [], []
    lock = Lock()

    def receive(m, cache):
        stamp = m.header.stamp.to_nsec()
        with lock:
            cache[stamp] = m
            if len(cache) > 100:
                del cache[min(cache)]
            if stamp not in clouds or stamp not in packets:
                return
            c, d = clouds.pop(stamp), packets.pop(stamp)
            if not d.velocity_valid:
                return
            channels = {ch.name: np.array(ch.values) for ch in c.channels}
            valid = channels["valid"] > .5
            axes = np.array([(p.x, p.y, p.z) for p in c.points])
            target = np.array([d.velocity.x, d.velocity.y, d.velocity.z])
            radial = np.array([b.velocity for b in d.beams])
            if [beam.id for beam in d.beams] != list(range(4)):
                errors.append("Unexpected beam ID in bridge output")
                return
            if [beam.valid for beam in d.beams] != valid.tolist():
                errors.append("Validity flags changed in bridge output")
                return
            checks.append((stamp, np.abs(axes - native).max(),
                           np.abs(radial[valid] - channels["radial_velocity"][valid]).max(),
                           np.linalg.norm(np.linalg.pinv(native) @ radial - target)))

    rospy.init_node("audit_aqua_beam_geometry", anonymous=True)
    rospy.Subscriber("/dvl/beams", PointCloud, receive, callback_args=clouds, queue_size=30)
    rospy.Subscriber("/dvl/data", DVL, receive, callback_args=packets, queue_size=30)
    start = time.monotonic()
    while not errors and len(checks) < count and time.monotonic() - start < 30:
        time.sleep(.05)
    if errors:
        raise ValueError(errors[0])
    if len(checks) < count:
        raise RuntimeError("Received too few matched full-rank DVL packets for the audit.")
    checks = np.array(checks[:count])
    report = dict(configured_rows=native.tolist(), paired_packets=count,
                  first_stamp_s=checks[0, 0] / 1e9, last_stamp_s=checks[-1, 0] / 1e9,
                  maximum_ray_component_error=float(checks[:, 1].max()),
                  maximum_measured_radial_difference_m_s=float(checks[:, 2].max()),
                  maximum_velocity_reconstruction_error_m_s=float(checks[:, 3].max()))
    print(json.dumps(report, indent=2))
    return 0 if (checks[:, 1:] < 1e-5).all() else 1


if __name__ == "__main__":
    sys.exit(verify(sys.argv[1]))
