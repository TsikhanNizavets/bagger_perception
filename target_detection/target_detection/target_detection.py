import cv2
import rclpy
import time
import numpy as np
from copy import deepcopy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2
from ultralytics import YOLOE
from message_filters import Subscriber, ApproximateTimeSynchronizer
from bagger_interfaces.msg import MaskedPointCloudArray
from sensor_msgs_py import point_cloud2


class TargetDetection(Node):
    def __init__(self):
        super().__init__('target_detection')

        self.show_yoloe_detections = self.declare_parameter('show_yoloe_detections', False).value
        self.bridge = CvBridge()
        self.model = YOLOE('yoloe-11s-seg.pt')
        self.model.set_classes(['red cube'])

        self.color_image_sub = Subscriber(
            self,
            Image,
            '/stereo/left/image_rect_color',
            QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,),
        )

        self.point_cloud_sub = Subscriber(
            self,
            PointCloud2,
            '/stereo/points2',
            QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,),
        )

        self.image_sync = ApproximateTimeSynchronizer([self.color_image_sub, self.point_cloud_sub],
                                                      queue_size=10, slop=0.05)
        self.image_sync.registerCallback(self.image_sync_callback)

        self.masked_point_cloud_pub = self.create_publisher(
            MaskedPointCloudArray,
            '/target_detection/masked_point_cloud_array',
            QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,),
        )

    def image_sync_callback(self, color_image_msg, point_cloud_msg):
        start = time.perf_counter()

        image = self.bridge.imgmsg_to_cv2(color_image_msg, desired_encoding='bgr8')

        if image.shape[:2] != (point_cloud_msg.height, point_cloud_msg.width):
            self.get_logger().error('Color image and cloud dimensions do not match')
            return

        result = self.model.predict(source=image, retina_masks=True, verbose=False)[0]

        masked_point_cloud_array = MaskedPointCloudArray()
        masked_point_cloud_array.header = point_cloud_msg.header

        for mask in result.masks or []:
            mask = mask.data[0].cpu().numpy()
            masked_point_cloud = self.mask_point_cloud(point_cloud_msg, mask > 0.5)
            masked_point_cloud_array.masked_point_cloud.append(masked_point_cloud)

        self.masked_point_cloud_pub.publish(masked_point_cloud_array)

        if self.show_yoloe_detections:
            cv2.imshow('YOLOE detections', result.plot())
            cv2.waitKey(1)

        elapsed_ms = (time.perf_counter() - start) * 1000
        self.get_logger().debug(f"Callback duration: {elapsed_ms:.1f} ms")

    def mask_point_cloud(self, point_cloud_msg, mask):
        mask = np.asarray(mask, dtype=bool)

        if mask.shape != (point_cloud_msg.height, point_cloud_msg.width):
            raise ValueError('Mask and cloud dimensions must match')

        masked = deepcopy(point_cloud_msg)

        dtype = point_cloud2.dtype_from_fields(
            masked.fields,
            point_step=masked.point_step,
        )

        dtype = dtype.newbyteorder(
            '>' if masked.is_bigendian else '<'
        )

        points = np.ndarray(
            shape=(masked.height, masked.width),
            dtype=dtype,
            buffer=masked.data,
            strides=(masked.row_step, masked.point_step),
        )

        outside = ~mask

        for field in ('x', 'y', 'z'):
            points[field][outside] = np.nan

        masked.is_dense = False

        return masked


def main(args=None):
    rclpy.init(args=args)
    node = TargetDetection()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.show_yoloe_detections:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
