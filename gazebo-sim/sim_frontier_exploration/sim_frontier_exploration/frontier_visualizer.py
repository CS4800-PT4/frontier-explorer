# Publishes visualization markers so we can see the frontiers in RViz

from visualization_msgs.msg import MarkerArray, Marker


class FrontierVisualizer:
    def __init__(self, node, frame_id='odom', z=1.0):
        self.node = node
        self.frame_id = frame_id
        self.z = z
        self.pub = node.create_publisher(MarkerArray, '/frontier_markers', 10)

    def publish_markers(self, frontiers, selected=None):
        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        stamp = self.node.get_clock().now().to_msg()
        for i, f in enumerate(frontiers):
            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = stamp
            m.ns = 'frontiers'
            m.id = i + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(f.position[0])
            m.pose.position.y = float(f.position[1])
            m.pose.position.z = float(self.z)
            m.pose.orientation.w = 1.0
            is_sel = selected is not None and f is selected
            s = 0.6 if is_sel else 0.3
            m.scale.x = m.scale.y = m.scale.z = s
            if is_sel:
                m.color.r, m.color.g, m.color.b = 0.0, 1.0, 0.0
            else:
                m.color.r, m.color.g, m.color.b = 1.0, 0.5, 0.0
            m.color.a = 0.9
            ma.markers.append(m)
        self.pub.publish(ma)
