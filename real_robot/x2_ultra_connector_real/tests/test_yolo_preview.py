import http.client
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from x2_kinematics.aimdk_bridge.yolo_preview import YoloPreview,make_server


class YoloPreviewTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        self.model=self.root/'best.pt';self.model.write_bytes(b'fixture - never loaded by these protocol tests')
        self.service=YoloPreview(self.model,'http://127.0.0.1:8765',self.root/'results')

    def tearDown(self):self.temp.cleanup()

    def test_only_local_forwarded_camera_source_is_allowed(self):
        for address in ('https://example.com','http://10.0.1.41','http://127.0.0.1:8765/private','http://127.0.0.1:8765?token=secret','http://user:password@127.0.0.1'):
            with self.assertRaises(ValueError):YoloPreview(self.model,address,self.root/'output')

    def test_invalid_configuration_does_not_change_current_detector(self):
        self.service.configure(True,.4,False)
        for invalid in (True,-1,0.,1.,float('nan'),'0.2'):
            with self.assertRaises(ValueError):self.service.configure(True,invalid,True)
        self.assertTrue(self.service.enabled);self.assertEqual(self.service.conf,.4);self.assertFalse(self.service.masks)

    def add_result(self,identity,source,raw,annotated):
        packet=dict(raw=raw,annotated=annotated,meta=dict(id=identity,source_frame_id=source),finished_ns=time.monotonic_ns())
        self.service.cache[identity]=packet;self.service.latest=packet

    def test_result_pair_and_saved_record_use_the_requested_frame(self):
        self.add_result('1','camera_100',b'first original',b'first overlay')
        self.add_result('2','camera_101',b'new original',b'new overlay')
        result=self.service.save('1');folder=Path(result['folder'])
        self.assertEqual((folder/'rgb.jpg').read_bytes(),b'first original')
        self.assertEqual((folder/'prediction.jpg').read_bytes(),b'first overlay')
        self.assertEqual(json.loads((folder/'prediction.json').read_text())['source_frame_id'],'camera_100')
        with self.assertRaises(ValueError):self.service.frame('999','raw')

    def test_http_rejects_foreign_origin_and_has_no_robot_control_endpoint(self):
        server=make_server(self.service,0);thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        port=server.server_port
        def request(method,path,body=None,origin=None):
            connection=http.client.HTTPConnection('127.0.0.1',port,timeout=3)
            headers={'Content-Type':'application/json','Origin':origin or f'http://127.0.0.1:{port}','X-Preview-Token':self.service.token}
            connection.request(method,path,json.dumps(body) if body is not None else None,headers)
            response=connection.getresponse();result=response.status,response.read();connection.close();return result
        try:
            with patch('urllib.request.urlopen') as upstream:
                self.assertEqual(request('POST','/api/command',{'op':'arm'})[0],404)
                self.assertEqual(request('POST','/api/config',{'enabled':True,'conf':.25,'masks':True},'https://untrusted.example')[0],403)
                self.assertEqual(request('POST','/api/config',{'enabled':True,'conf':.25,'masks':True})[0],200)
                upstream.assert_not_called()
            self.assertEqual(json.loads(request('GET','/api/state')[1])['robot_commands_sent'],0)
        finally:server.shutdown();server.server_close();thread.join()


if __name__=='__main__':unittest.main()
