#!/usr/bin/env python3
"""Clover ROS1 inspection node. Results are derived only from camera images and TF."""
import json
import math
import threading
import time

import cv2
import numpy as np
import rospy
import tf
from cv_bridge import CvBridge
from clover import srv
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from mavros_msgs.srv import CommandBool

class Inspector:
    def __init__(self):
        rospy.init_node("lep_inspection")
        self.bridge=CvBridge(); self.tf=tf.TransformListener()
        self.K=None; self.frame="inspection_camera_optical"; self.lock=threading.RLock()
        self.items={}; self.poles=[]; self.stop=threading.Event(); self.running=False
        self.killed=False
        self.pub=rospy.Publisher("/insulators",String,queue_size=1,latch=True)
        rospy.Subscriber("/inspection_camera/camera_info",CameraInfo,self.camera_info,queue_size=1)
        rospy.Subscriber("/inspection_camera/image_raw",Image,self.image,queue_size=1)
        rospy.Service("/mission/start",Trigger,self.start)
        rospy.Service("/mission/stop",Trigger,self.stop_mission)
        rospy.Service("/mission/kill",Trigger,self.kill)
        self.nav=rospy.ServiceProxy("/navigate",srv.Navigate)
        self.telemetry=rospy.ServiceProxy("/get_telemetry",srv.GetTelemetry)
        self.land=rospy.ServiceProxy("/land",Trigger)
        self.arm=rospy.ServiceProxy("/mavros/cmd/arming",CommandBool)
        rospy.spin()

    def camera_info(self,msg):
        self.K=np.array(msg.K,dtype=np.float64).reshape(3,3); self.frame=msg.header.frame_id or self.frame

    def image(self,msg):
        if self.K is None: return
        try: im=self.bridge.imgmsg_to_cv2(msg,"bgr8")
        except Exception: return
        hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV)
        mask=cv2.inRange(hsv,np.array([96,90,45]),np.array([135,255,255]))
        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        contours=[c for c in contours if cv2.contourArea(c)>180]
        if not contours: return
        c=max(contours,key=cv2.contourArea); p=cv2.approxPolyDP(c,.04*cv2.arcLength(c,True),True)
        if len(p)!=4: return
        pts=p.reshape(4,2).astype(np.float32)
        sums=pts.sum(axis=1); diffs=np.diff(pts,axis=1).ravel()
        pts=np.array([pts[np.argmin(sums)],pts[np.argmin(diffs)],pts[np.argmax(sums)],pts[np.argmax(diffs)]],np.float32)
        obj=np.array([[-.1,-.1,0],[.1,-.1,0],[.1,.1,0],[-.1,.1,0]],np.float32)
        ok,rvec,tvec=cv2.solvePnP(obj,pts,self.K,np.zeros(5),flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok or float(tvec[2])<=0: return
        R,_=cv2.Rodrigues(rvec); stamp=msg.header.stamp
        try: trans,quat=self.tf.lookupTransform("aruco_map",self.frame,stamp)
        except Exception: return
        T=tf.transformations.quaternion_matrix(quat)[:3,:3]
        Rm=T.dot(R); center=T.dot(tvec.reshape(3))+np.array(trans)+Rm.dot([0,.6,-.306])
        face_yaw=math.atan2(Rm[1,2],Rm[0,2])
        pole=self.identify(center)
        slots={1:(.60,-.60),2:(-.60,-.60),3:(-.60,-.30),4:(.60,-.30)}
        samples=[]
        for n,(x,y) in slots.items():
            uv,_=cv2.projectPoints(np.array([[x,y,0]],np.float32),rvec,tvec,self.K,np.zeros(5))
            u,v=np.rint(uv[0,0]).astype(int); crop=hsv[max(0,v-8):v+9,max(0,u-8):u+9]
            color=self.classify(crop)
            if color: samples.append({"slot":n,"color":color,"state":{"black":"исправен","brown":"износ","red":"дефект"}[color]})
        with self.lock:
            for item in samples:
                item.update({"pole_id":pole,"x":float(center[0]),"y":float(center[1]),"face_yaw":face_yaw})
                self.items[(pole,item["slot"])]=item
            self.publish()

    def identify(self,center):
        for p in self.poles:
            if math.hypot(center[0]-p[1],center[1]-p[2])<.45: return p[0]
        name="pole_%d"%(len(self.poles)+1)
        self.poles.append((name,float(center[0]),float(center[1])))
        return name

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
        self.pub.publish(String(data=json.dumps({"mission_state":"active" if self.running else "idle","items":list(self.items.values())},ensure_ascii=False)))

    def start(self,_):
        if self.running:return TriggerResponse(success=False,message="Mission already active")
        self.stop.clear(); self.killed=False; self.running=True
        threading.Thread(target=self.mission,daemon=True).start()
        return TriggerResponse(success=True,message="Mission started")

    def stop_mission(self,_):
        self.stop.set()
        return TriggerResponse(success=True,message="Safe return requested")

    def kill(self,_):
        self.stop.set(); self.killed=True
        try: result=self.arm(False)
        except Exception as e:return TriggerResponse(success=False,message=str(e))
        return TriggerResponse(success=bool(result.success),message="Disarm requested")

    def go(self,x,y,z,yaw=float("nan"),frame="aruco_map",arm=False,ignore_stop=False):
        self.nav(x=x,y=y,z=z,yaw=yaw,speed=.5,frame_id=frame,auto_arm=arm)
        end=time.time()+45
        while not rospy.is_shutdown() and time.time()<end:
            if self.stop.is_set() and not ignore_stop: return False
            try:
                t=self.telemetry(frame_id="navigate_target")
                if math.sqrt(t.x*t.x+t.y*t.y+t.z*t.z)<.22:return True
            except Exception:pass
            rospy.sleep(.2)
        return False

    def mission(self):
        home=None; takeoff_started=False
        try:
            start=self.telemetry(frame_id="aruco_map")
            home=(start.x,start.y)
            takeoff_started=True
            if not self.go(0,0,1.3,frame="body",arm=True):return
            # Image-only raster search; no generated layout or truth data is loaded.
            ys=np.arange(-5.0,5.01,1.5)
            xs=np.arange(-5.0,5.01,1.5)
            for row,y in enumerate(ys):
                order=xs if row%2==0 else xs[::-1]
                for x in order:
                    if self.stop.is_set():break
                    for yaw in (0,math.pi/2,math.pi,-math.pi/2):
                        if not self.go(float(x),float(y),1.3,float(yaw)):break
                        rospy.sleep(.5)
                if self.stop.is_set():break
        except Exception as e:rospy.logerr("Mission failed: %s",e)
        finally:
            if takeoff_started and not self.killed:
                try:
                    if home is not None:self.go(home[0],home[1],1.3,ignore_stop=True)
                    self.land()
                except Exception as e:rospy.logerr("Return/land failed: %s",e)
            self.running=False
            with self.lock:self.publish()

if __name__=="__main__":
    Inspector()
