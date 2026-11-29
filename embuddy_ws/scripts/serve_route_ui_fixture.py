"""Isolated UI fixture. Never initializes ROS or starts robot processes."""
import argparse,hashlib,json,shutil,socket,subprocess,time
from pathlib import Path
from http.server import ThreadingHTTPServer
import numpy as np
import yaml
from PIL import Image
from validate_web_console import FakeBridge
from web_console import App,Handler
from waypoint_store import WaypointStore


class DemoApp(App):
    def start(self,kind):raise ValueError('隔离界面测试不启动机器人任务')
    def recover_odin(self,progress):
        progress('隔离测试：等待Odin模拟重置');time.sleep(.3)
        self.bridge.messages={k:v for k,v in self.bridge.messages.items() if k=='graph'}
        self.bridge.set('sensor_health',{'ready':True,'reason':''})
        return {'message':'隔离测试：Odin模拟重置完成，没有访问真实设备'}
    def action(self,action,payload,job=None):
        result=super().action(action,payload,job)
        if action=='route/capture':
            body=self.bridge.messages['body']['value'];body['x']+=.7;body['y']+=.3;body['yaw']+=.2
            self.bridge.messages['pose']['value'].update(x=body['x'],y=body['y'],yaw=body['yaw'])
        return result


class FixtureHandler(Handler):
    def do_GET(self):
        # Test fixture only: switch fake localization without touching ROS.
        if self.path in ['/fixture/localization/off','/fixture/localization/on']:
            self.app.bridge.messages['pose']['age']=3 if self.path.endswith('/off') else 0
            return self.respond(200,{'localized':self.path.endswith('/on')})
        super().do_GET()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--route-obstacles',action='store_true');args=parser.parse_args()
    source=Path(__file__).resolve().parents[1];root=source/'data/ui_fixture'/str(time.time_ns());directory=root/'data/maps/demo';directory.mkdir(parents=True)
    shutil.copytree(source/'web',root/'web');index=root/'web/index.html';index.write_text(index.read_text().replace('T800 现场控制台','隔离界面测试 · 无机器人控制'))
    pixels=np.full((80,100),254,dtype=np.uint8);pixels[:2]=0;pixels[-2:]=0;pixels[:,:2]=0;pixels[:,-2:]=0
    config={'image':'map.pgm','resolution':.05,'origin':[0.,0.,0.],'negate':0,'free_thresh':.196,'occupied_thresh':.65}
    Image.fromarray(np.flipud(pixels)).save(directory/'map.pgm');(directory/'map.yaml').write_text(yaml.safe_dump(config))
    data=np.random.default_rng(4).normal(size=(300,3))
    with (directory/'map.pcd').open('w') as stream:
        stream.write('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 300\nHEIGHT 1\nPOINTS 300\nDATA ascii\n');np.savetxt(stream,data)
    digest=hashlib.sha256((directory/'map.pcd').read_bytes()).hexdigest()
    bundle={'map_id':digest[:16],'map_version':hashlib.sha256(pixels.tobytes()+json.dumps(config,sort_keys=True).encode()).hexdigest()[:16],
      'frame_id':'embuddy/map','source_session':str(directory),'source_pcd_sha256':digest,'floor_normal':[0,0,1],'floor_offset':0,'reference_sensor_height_m':1.5}
    (directory/'map_bundle.json').write_text(json.dumps(bundle));app=DemoApp(root,FakeBridge(bundle));server=ThreadingHTTPServer(('0.0.0.0',8091),FixtureHandler)
    if args.route_obstacles:
        store=WaypointStore(directory);store.create_route('避障模拟验收')
        candidate=dict(app.bridge.messages['body']['value'],x=1.,y=2.,yaw=0.)
        store.capture_route('避障模拟验收',candidate,'起点');candidate.update(x=4.,yaw=1.)
        store.capture_route('避障模拟验收',candidate,'终点');store.finish_route('避障模拟验收')
    server.daemon_threads=True;server.app=app;server.allowed_hosts={'127.0.0.1','localhost',*subprocess.check_output(['hostname','-I'],text=True).split()}
    print('UI fixture :8091',root,flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close();app.close()


if __name__=='__main__':main()
