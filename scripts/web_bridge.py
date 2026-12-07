#!/usr/bin/env python3
"""ROS 2 HTTP bridge for the local dashboard."""
import json
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from concurrent.futures import ThreadPoolExecutor

class Bridge(Node):
    def __init__(self):
        super().__init__("lep_web_bridge")
        self.state={"mission_state":"idle","items":[]}
        self.executor=ThreadPoolExecutor(max_workers=1)
        self.create_subscription(String,"/insulators",self.update,10)
        self.clients={a:self.create_client(Trigger,"/mission/"+a) for a in ("start","stop","kill")}
    def update(self,msg):
        try:self.state=json.loads(msg.data)
        except Exception:pass

def main(args=None):
    rclpy.init(args=args); node=Bridge()
    import threading
    threading.Thread(target=rclpy.spin,args=(node,),daemon=True).start()
    class Handler(BaseHTTPRequestHandler):
        def send_json(self,obj,status=200):
            body=json.dumps(obj,ensure_ascii=False).encode()
            self.send_response(status);self.send_header("Content-Type","application/json; charset=utf-8")
            self.send_header("Content-Length",str(len(body)));self.end_headers();self.wfile.write(body)
        def do_GET(self):
            if self.path=="/api/state":return self.send_json(node.state)
            if self.path!="/":return self.send_error(404)
            body=(Path(__file__).resolve().parents[1]/"web"/"index.html").read_bytes()
            self.send_response(200);self.send_header("Content-Type","text/html; charset=utf-8")
            self.send_header("Content-Length",str(len(body)));self.end_headers();self.wfile.write(body)
        def do_POST(self):
            name=self.path.rsplit("/",1)[-1]; client=node.clients.get(name)
            if not client:return self.send_error(404)
            if not client.wait_for_service(timeout_sec=2):return self.send_json({"success":False,"message":"mission node unavailable"},503)
            future=client.call_async(Trigger.Request())
            import time
            deadline=time.time()+3
            while not future.done() and time.time()<deadline:time.sleep(.02)
            if not future.done():return self.send_json({"success":False,"message":"service timeout"},504)
            res=future.result();return self.send_json({"success":res.success,"message":res.message})
        def log_message(self,*a):pass
    try:ThreadingHTTPServer(("127.0.0.1",8080),Handler).serve_forever()
    finally:node.destroy_node();rclpy.shutdown()

if __name__=="__main__":main()
