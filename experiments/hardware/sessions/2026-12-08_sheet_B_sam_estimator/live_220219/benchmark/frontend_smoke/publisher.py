import io,json,time
from pathlib import Path
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header
rclpy.init();node=Node('sam_transport_smoke');qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
root=Path('/tmp/sam_frontend_smoke');cams=('overhead','blue_wrist','silver_wrist');counts={c:0 for c in cams}
pubs={c:node.create_publisher(CompressedImage,f'/fabric/sam_shadow/{c}/rgb/compressed',qos) for c in cams}
subs=[]
for c in cams:
 def receive(m,c=c):
  assert m.format=='png';im=Image.open(io.BytesIO(m.data));assert im.size==(1920,1080)
  assert im.getextrema()==(0,255);counts[c]+=1
 subs.append(node.create_subscription(CompressedImage,f'/fabric/sam_shadow/{c}/mask/compressed',receive,qos))
data={c:(root/'initial'/f'{c}.jpg').read_bytes() for c in cams}
def emit():
 for c in cams:pubs[c].publish(CompressedImage(header=Header(stamp=node.get_clock().now().to_msg(),frame_id=c+'_synthetic'),format='jpeg',data=data[c]))
node.create_timer(1/15,emit);end=time.monotonic()+18
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
(root/'transport.json').write_text(json.dumps(counts)+'\n');print(counts,flush=True)
assert all(counts[c]>0 for c in cams)
node.destroy_node();rclpy.try_shutdown()
