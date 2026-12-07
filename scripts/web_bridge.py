#!/usr/bin/env python3
"""Local HTTP dashboard bridge for the ROS mission services and result topic."""
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger

state={"mission_state":"idle","items":[]}
def update(msg):
    global state
    try: state=json.loads(msg.data)
    except Exception: pass

class Handler(BaseHTTPRequestHandler):
    def send_json(self,obj,status=200):
        body=json.dumps(obj,ensure_ascii=False).encode("utf-8")
        self.send_response(status);self.send_header("Content-Type","application/json; charset=utf-8")
        self.send_header("Content-Length",str(len(body)));self.end_headers();self.wfile.write(body)
    def do_GET(self):
        if self.path=="/api/state":return self.send_json(state)
        if self.path!="/":return self.send_error(404)
        body=(Path(__file__).resolve().parents[1]/"web"/"index.html").read_bytes()
        self.send_response(200);self.send_header("Content-Type","text/html; charset=utf-8")
        self.send_header("Content-Length",str(len(body)));self.end_headers();self.wfile.write(body)
    def do_POST(self):
        service={"/api/start":"/mission/start","/api/stop":"/mission/stop","/api/kill":"/mission/kill"}.get(self.path)
        if not service:return self.send_error(404)
        try:
            rospy.wait_for_service(service,timeout=3)
            result=rospy.ServiceProxy(service,Trigger)()
            return self.send_json({"success":result.success,"message":result.message})
        except Exception as e:return self.send_json({"success":False,"message":str(e)},503)
    def log_message(self,*args):pass

if __name__=="__main__":
    rospy.init_node("lep_web_bridge")
    rospy.Subscriber("/insulators",String,update,queue_size=1)
    ThreadingHTTPServer(("127.0.0.1",8080),Handler).serve_forever()
