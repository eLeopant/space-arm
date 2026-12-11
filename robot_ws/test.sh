cat > ~/space-arm_ws/pub_ee_target.py <<'EOF'
#!/usr/bin/env python3
"""读当前末端位姿 → 加偏移 → 发到 /target_pose"""
import argparse, sys, time
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PoseStamped


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', default='openarm_body_link0')
    ap.add_argument('--tip', default='openarm_left_link7')
    ap.add_argument('--dx', type=float, default=0.0)
    ap.add_argument('--dy', type=float, default=0.0)
    ap.add_argument('--dz', type=float, default=0.03)
    ap.add_argument('--topic', default='/target_pose')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    rclpy.init()
    node = Node('pub_ee_target')
    buf = Buffer()
    TransformListener(buf, node)

    tr = None
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tr = buf.lookup_transform(args.base, args.tip, rclpy.time.Time())
            break
        except Exception:
            pass
    if tr is None:
        print(f'!! 拿不到 {args.base} -> {args.tip}，检查节点/TF 是否在跑')
        return 1

    t, q = tr.transform.translation, tr.transform.rotation
    print(f'当前末端位姿（{args.base} 下）:')
    print(f'  position = [{t.x:+.4f}, {t.y:+.4f}, {t.z:+.4f}]')
    print(f'  quat     = [{q.x:+.4f}, {q.y:+.4f}, {q.z:+.4f}, {q.w:+.4f}]')

    tx, ty, tz = t.x + args.dx, t.y + args.dy, t.z + args.dz
    print(f'目标（偏移 {args.dx:+.3f}, {args.dy:+.3f}, {args.dz:+.3f}）:')
    print(f'  position = [{tx:+.4f}, {ty:+.4f}, {tz:+.4f}]')

    if args.dry_run:
        print('--dry-run：不发布')
        return 0

    pub = node.create_publisher(PoseStamped, args.topic, 10)
    msg = PoseStamped()
    msg.header.frame_id = args.base
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x = tx
    msg.pose.position.y = ty
    msg.pose.position.z = tz
    msg.pose.orientation = q          # 姿态原样不变，保证 IK 有解

    for _ in range(20):
        if pub.get_subscription_count() > 0:
            break
        time.sleep(0.1)
    pub.publish(msg)
    print('已发布到', args.topic)
    time.sleep(0.5)
    return 0


if __name__ == '__main__':
    sys.exit(main())
EOF