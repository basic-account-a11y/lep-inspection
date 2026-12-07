#!/usr/bin/env python3
"""ROS 2 mission node for Clover 2 Jazzy."""
import json
import math
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import String
from std_srvs.srv import Trigger
from clover2 import Clover2
from clover2.clients import NavigationCanceledError
from cv_bridge import CvBridge

class Mission(Node):
    def __init__(self):
        super().__init__("lep_inspection")
        self.drone=Clover2("lep_flight_client")
        self.pub=self.create_publisher(String,"/insulators",10)
        self.create_service(Trigger,"/mission/start",self.start)
        self.create_service(Trigger,"/mission/stop",self.stop)
        self.create_service(Trigger,"/mission/kill",self.kill)
        self.camera=self.drone.camera("front_camera")
        self.bridge=CvBridge()
        self.tf_buffer=Buffer()
        self.tf_listener=TransformListener(self.tf_buffer,self)
        self.stop_event=threading.Event()
        self.lock=threading.RLock()
        self.running=False
        self.killed=False
        self.items={}
        self.poles=[]
        self._task=None
        self.timer=self.create_timer(0.5,self.detect)

    def start(self,request,response):
        if self.running:
            response.success=False; response.message="Mission already active"; return response
        self.stop_event.clear(); self.killed=False; self.running=True
        threading.Thread(target=self.mission,daemon=True).start()
        response.success=True; response.message="Mission started"; return response

    def stop(self,request,response):
        self.stop_event.set()
        if self._task:
            try:self._task.cancel()
            except Exception:pass
        response.success=True; response.message="Return and land requested"; return response

    def kill(self,request,response):
        self.killed=True; self.stop_event.set()
        if self._task:
            try:self._task.cancel()
            except Exception:pass
        try:self.drone.disarm(); response.success=True; response.message="Disarm requested"
        except Exception as e:response.success=False; response.message=str(e)
        return response

    def navigate(self,frame_id,**kwargs):
        self._task=self.drone.navigate(frame_id=frame_id,**kwargs)
        try:
            while not self.stop_event.is_set():
                try:self._task.wait(timeout=0.25); return True
                except TimeoutError:continue
            self._task.cancel(); return False
        except NavigationCanceledError:return False
        finally:self._task=None

    def mission(self):
        home=None; airborne=False
        try:
            pos=self.drone.get_position("map")
            home=(pos.x,pos.y)
            self.drone.arm()
            airborne=True
            if not self.navigate("base_link",z=1.3,speed=0.4):return
            grid=np.arange(-5.0,5.01,1.5)
            for row,y in enumerate(grid):
                for x in (grid if row%2==0 else grid[::-1]):
                    if self.stop_event.is_set():break
                    for yaw in (0.0,math.pi/2,math.pi,-math.pi/2):
                        if not self.navigate("map",x=float(x),y=float(y),z=1.3,yaw=yaw,speed=0.5):break
                        time.sleep(0.25)
                if self.stop_event.is_set():break
        except Exception as e:self.get_logger().error("Mission error: %s"%e)
        finally:
            if airborne and not self.killed:
                try:
                    self.stop_event.clear()
                    if home:self.drone.navigate_wait("map",x=home[0],y=home[1],z=1.3,speed=0.5)
                    self.drone.land()
                except Exception as e:self.get_logger().error("Return/land error: %s"%e)
            self.running=False
            self.publish()

    def detect(self):
        try:
            msg=self.camera.get_image_msg()
            bgr=self.bridge.imgmsg_to_cv2(msg,"bgr8")
            info=self.camera.get_camera_info()
            K=np.asarray(info.k,dtype=np.float64).reshape(3,3)
            hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV)
            mask=cv2.inRange(hsv,np.array([96,90,45]),np.array([135,255,255]))
            contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
            contours=[c for c in contours if cv2.contourArea(c)>180]
            if not contours:return
            p=cv2.approxPolyDP(max(contours,key=cv2.contourArea),3,True)
            if len(p)!=4:return
            pts=p.reshape(4,2).astype(np.float32)
            order=np.argsort(pts[:,0]+pts[:,1])
            # Use canonical image corner order for planar PnP.
            tl=pts[order[0]]; br=pts[order[-1]]
            rem=[q for q in pts if not np.array_equal(q,tl) and not np.array_equal(q,br)]
            tr,bl=sorted(rem,key=lambda q:q[0],reverse=True)
            image=np.array([tl,tr,br,bl],np.float32)
            obj=np.array([[-.1,-.1,0],[.1,-.1,0],[.1,.1,0],[-.1,.1,0]],np.float32)
            ok,rvec,tvec=cv2.solvePnP(obj,image,K,np.asarray(info.d),flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:return
            tfm=self.tf_buffer.lookup_transform("map",msg.header.frame_id,Time())
            tr=tfm.transform.translation
            q=tfm.transform.rotation
            x,y,z,w=q.x,q.y,q.z,q.w
            Rmc=np.array([
                [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
            Rco,_=cv2.Rodrigues(rvec); Rmo=Rmc.dot(Rco)
            center=np.array([tr.x,tr.y,tr.z])+Rmc.dot(tvec.reshape(3))+Rmo.dot([0,.6,-.306])
            pole=self.identify(center)
            slots={1:(.60,-.60),2:(-.60,-.60),3:(-.60,-.30),4:(.60,-.30)}
            found=[]
            for slot,(sx,sy) in slots.items():
                uv,_=cv2.projectPoints(np.array([[sx,sy,0]],np.float32),rvec,tvec,K,np.asarray(info.d))
                u,v=np.rint(uv[0,0]).astype(int)
                crop=hsv[max(0,v-8):v+9,max(0,u-8):u+9]
                color=self.classify(crop)
                if color:
                    found.append({"pole_id":pole,"x":float(center[0]),"y":float(center[1]),
                        "slot":slot,"color":color,
                        "state":{"black":"исправен","brown":"износ","red":"дефект"}[color]})
            with self.lock:
                for item in found:self.items[(pole,item["slot"])]=item
                self.publish()
        except Exception as e:self.get_logger().debug("Vision frame unavailable: %s"%e)

    def identify(self,center):
        for pole,x,y in self.poles:
            if math.hypot(center[0]-x,center[1]-y)<.45:return pole
        pole="pole_%d"%(len(self.poles)+1)
        self.poles.append((pole,float(center[0]),float(center[1])))
        return pole

    @staticmethod
    def classify(crop):
        if crop.size==0:return None
        h,s,v=cv2.split(crop); total=v.size
        if np.count_nonzero(v<65)/total>.25:return "black"
        red=((h<8)|(h>170))&(s>100)&(v>60)
        if np.count_nonzero(red)/total>.18:return "red"
        brown=(h>=5)&(h<25)&(s>70)&(v>35)&(v<180)
        if np.count_nonzero(brown)/total>.18:return "brown"
        return None

    def publish(self):
        msg=String()
        msg.data=json.dumps({"mission_state":"active" if self.running else "idle","items":list(self.items.values())},ensure_ascii=False)
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node=Mission()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()

if __name__=="__main__":main()
