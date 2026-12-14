from io import BytesIO
import http.client
import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from x2_kinematics.aimdk_bridge.camera_stream import CameraFrames,CameraWorker,depth_preview
from x2_kinematics.aimdk_bridge.dashboard import PanelStore,make_server


def rgb(color):
    output=BytesIO();Image.new('RGB',(32,24),color).save(output,format='JPEG');return output.getvalue()


class CameraFrameTests(unittest.TestCase):
    def test_capture_saves_requested_rgb_bytes_even_when_new_frames_arrive(self):
        with tempfile.TemporaryDirectory() as folder:
            frames=CameraFrames(folder);first=rgb('red');later=rgb('blue')
            identity=frames.add('rgb',first,'image/jpeg',100,width=32,height=24)
            frames.add('rgb',later,'image/jpeg',200,width=32,height=24)
            result=frames.capture(identity)
            self.assertEqual((Path(folder)/result['name']).read_bytes(),first)
            self.assertEqual(result['frame_id'],identity);self.assertFalse(result['depth_saved'])
            self.assertEqual([p.suffix for p in Path(folder).iterdir()],['.jpg'])

    def test_cache_eviction_never_silently_captures_a_new_frame_and_depth_cannot_be_saved(self):
        with tempfile.TemporaryDirectory() as folder:
            frames=CameraFrames(folder,capacity=2)
            old=frames.add('rgb',rgb('red'),'image/jpeg',1)
            depth=frames.add('depth',b'preview','image/jpeg',2)
            frames.add('rgb',rgb('green'),'image/jpeg',3)
            for identity in (old,depth,'../config.json',None):
                with self.assertRaises(ValueError):frames.capture(identity)
            self.assertEqual(list(Path(folder).iterdir()),[])

    def test_depth_uint16_padding_big_endian_and_invalid_float_samples(self):
        raw=np.array([[1000,0,0],[2000,500,0]],dtype='>u2')
        message=Obj(height=2,width=2,step=6,is_bigendian=True,encoding='16UC1',data=raw.tobytes())
        data,meta=depth_preview(message)
        self.assertEqual(meta['valid_fraction'],.75)
        image=np.array(Image.open(BytesIO(data)))
        self.assertEqual(image.shape,(2,2,3))
        # A larger float image checks black invalid pixels away from JPEG edges.
        raw=np.ones((40,40),dtype='<f4');raw[:20,:]=float('nan')
        message=Obj(height=40,width=40,step=160,is_bigendian=False,encoding='32FC1',data=raw.tobytes())
        data,meta=depth_preview(message)
        self.assertEqual(meta['valid_fraction'],.5)
        self.assertLess(np.max(np.array(Image.open(BytesIO(data)))[2:10]),4)
        message.step=159
        with self.assertRaises(ValueError):depth_preview(message)

    def test_compressed_color_preserves_original_and_staleness_is_reported(self):
        with tempfile.TemporaryDirectory() as folder:
            frames=CameraFrames(folder,timeout_s=.001)
            data=rgb('red')
            message=Obj(data=data,header=Obj(frame_id='camera',stamp=Obj(sec=5,nanosec=10)))
            identity=frames.compressed_rgb(message)
            self.assertEqual(frames.get(identity)['data'],data)
            self.assertEqual(frames.state()['rgb']['source_ns'],5_000_000_010)
            # Windows monotonic clock ticks can exceed a 5ms real sleep.
            expired_ns=frames.get(identity)['received_ns']+5_000_000
            with patch('x2_kinematics.aimdk_bridge.camera_stream.time.monotonic_ns',return_value=expired_ns):
                self.assertFalse(frames.state()['rgb']['fresh'])
            message.data=b'not an image'
            with self.assertRaises(Exception):frames.compressed_rgb(message)


class CameraHttpTests(unittest.TestCase):
    def test_read_only_preview_capture_and_download_never_create_motor_commands(self):
        with tempfile.TemporaryDirectory() as folder:
            store=PanelStore('camera-http',False)
            store.camera=CameraWorker({'panel_camera_preview_hz':5},'demo',folder)
            server=make_server(store,0);thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            port=server.server_port
            def request(method,path,body=None,origin=None):
                conn=http.client.HTTPConnection('127.0.0.1',port,timeout=8)
                headers={'Content-Type':'application/json','X-Panel-Token':store.token,'Origin':origin or f'http://127.0.0.1:{port}'}
                conn.request(method,path,None if body is None else json.dumps(body),headers)
                response=conn.getresponse();result=response.status,response.read();conn.close();return result
            try:
                self.assertEqual(request('POST','/api/camera/preview',{'enabled':True},'https://untrusted.example')[0],403)
                self.assertEqual(request('POST','/api/camera/preview',{'enabled':True})[0],200)
                for _ in range(30):
                    state=json.loads(request('GET','/api/camera/state')[1])
                    if state.get('rgb') and state.get('depth'):break
                    time.sleep(.05)
                self.assertEqual(state['backend'],'demo');self.assertTrue(state['rgb']['fresh'])
                identity=state['rgb']['id'];expected=request('GET','/api/camera/frame/'+identity)[1]
                response,data=request('POST','/api/camera/capture',{'frame_id':identity})
                self.assertEqual(response,200);capture=json.loads(data)
                self.assertEqual(request('GET',capture['download_url'])[1],expected)
                self.assertEqual(len(list(Path(folder).iterdir())),1)
                self.assertFalse(store.control_available);self.assertEqual(list(store.pending),[]);self.assertIsNone(store.owner)
                self.assertEqual(request('GET','/api/camera/files/../../configs/robot.json')[0],409)
                self.assertEqual(request('POST','/api/camera/preview',{'enabled':False})[0],200)
                self.assertFalse(json.loads(request('GET','/api/camera/state')[1])['running'])
                self.assertEqual(request('GET',capture['download_url'])[1],expected)
            finally:
                store.camera.close();server.shutdown();server.server_close();thread.join()


if __name__=='__main__':unittest.main()
