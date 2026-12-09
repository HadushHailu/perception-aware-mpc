"""Audit or render a self-contained recorded episode, without rerunning a policy.

Set MUJOCO_GL=egl before invoking render in a headless environment.
"""
import argparse
import csv
import json
from pathlib import Path
import shutil
import subprocess

import mujoco
import numpy as np

from perception_mpc.simulation.recording import sha256


class RecordedEpisode:
    def __init__(self,path):
        self.path=Path(path);self.metadata=json.loads((self.path/'recording.json').read_text())
        meta=self.metadata
        if meta['schema_version']!=1 or meta['status']=='in_progress':raise ValueError('Unsupported or unfinished recording')
        if meta['mujoco_version']!=mujoco.__version__:raise ValueError('Replay requires recorded MuJoCo version')
        for filename,key in [('model.mjb','model_sha256'),('states.npz','states_sha256'),('updates.json','updates_sha256')]:
            if sha256(self.path/filename)!=meta[key]:raise ValueError('Recording checksum mismatch: '+filename)
        self.model=mujoco.MjModel.from_binary_path(str(self.path/'model.mjb'));self.data=mujoco.MjData(self.model)
        self.spec=meta['state_spec']
        with np.load(self.path/'states.npz',allow_pickle=False) as arrays:self.arrays={k:arrays[k] for k in arrays.files}
        self.updates=json.loads((self.path/'updates.json').read_text());self.states=self.arrays['states'];self.times=self.states[:,0]
        if self.spec!=int(mujoco.mjtState.mjSTATE_INTEGRATION) or self.states.shape!=(meta['samples'],mujoco.mj_stateSize(self.model,self.spec)):
            raise ValueError('State schema mismatch')
        if not np.isfinite(self.states).all() or np.any(np.diff(self.times)<-1e-10):raise ValueError('Nonfinite or nonmonotone state data')

    def restore(self,index):
        mujoco.mj_setState(self.model,self.data,self.states[index],self.spec)
        mujoco.mj_forward(self.model,self.data)
        return self.data

    def audit(self):
        """Check all stored poses/contacts and every uninterrupted one-step transition."""
        position_error=rotation_error=state_error=contact_error=boundary_error=0.;transitions=0
        physics=self.metadata['sample_kinds']['physics'];command=self.metadata['sample_kinds']['command']
        offsets=self.arrays['contact_offsets'];contacts=self.arrays['contacts'];step=self.model.opt.timestep
        for i in range(len(self.states)):
            data=self.restore(i)
            position_error=max(position_error,float(np.max(np.abs(data.xpos-self.arrays['body_positions'][i]))))
            rotation_error=max(rotation_error,float(np.max(np.abs(data.xquat-self.arrays['body_quaternions'][i]))))
            stored=contacts[offsets[i]:offsets[i+1]];actual=np.array([(c.geom1,c.geom2,c.dist) for c in data.contact]).reshape(-1,3)
            if actual.shape!=stored.shape or not np.array_equal(actual[:,:2],stored[:,:2]):raise ValueError(f'Contact identity mismatch at sample {i}')
            if len(stored):contact_error=max(contact_error,float(np.max(np.abs(actual[:,2]-stored[:,2]))))
            if i+1<len(self.states) and self.arrays['kinds'][i+1]==physics:
                if not np.isclose(self.times[i+1]-self.times[i],step,atol=1e-10,rtol=0):raise ValueError('Physics sample interval mismatch')
                # Restore warm start after the audit forward pass before advancing.
                mujoco.mj_setState(self.model,data,self.states[i],self.spec)
                mujoco.mj_step(self.model,data);mujoco.mj_forward(self.model,data)
                advanced=np.empty(self.states.shape[1]);mujoco.mj_getState(self.model,data,advanced,self.spec)
                state_error=max(state_error,float(np.max(np.abs(advanced-self.states[i+1]))));transitions+=1
            elif i+1<len(self.states):
                if self.arrays['kinds'][i+1]!=command or abs(self.times[i+1]-self.times[i])>1e-10:raise ValueError('Invalid command boundary')
                prefix=1+self.model.nq+self.model.nv+self.model.na
                boundary_error=max(boundary_error,float(np.max(np.abs(self.states[i+1,:prefix]-self.states[i,:prefix]))))
        passed=position_error<=1e-10 and rotation_error<=1e-10 and contact_error<=1e-10 and state_error<=1e-8 and boundary_error<=1e-12
        return dict(passed=passed,samples=len(self.states),physics_transitions=transitions,
                    maximum_body_position_error_m=position_error,maximum_body_quaternion_error=rotation_error,
                    maximum_contact_distance_error_m=contact_error,maximum_integration_state_error=state_error,
                    maximum_command_boundary_physics_error=boundary_error,
                    scope='State reconstruction and one-step physics replay, not a controller/perception rerun',
                    source_recording_sha256=sha256(self.path/'recording.json'))

    def frame_indices(self,fps):
        if not np.isfinite(fps) or fps<=0:raise ValueError('FPS must be positive and finite')
        times=self.times[0]+np.arange(int(np.floor((self.times[-1]-self.times[0])*fps+1e-8))+1)/fps
        indices=np.searchsorted(self.times,times+1e-10,side='right')-1
        return times,np.maximum(indices,0)


def render(episode,output,*,fps=30,width=320,height=240,views=('overview','top','wrist_rgbd'),snapshots=()):
    """Render original states into a labeled multi-view MP4 and selected PNGs."""
    from PIL import Image,ImageDraw,ImageFont
    if shutil.which('ffmpeg') is None:raise RuntimeError('ffmpeg is required to encode MP4')
    if width<32 or height<32 or width%2 or height%2:raise ValueError('Tile dimensions must be even and at least 32')
    if not views or any(name not in episode.metadata['camera_names'] for name in views):raise ValueError('Unknown or empty camera list')
    times,indices=episode.frame_indices(fps)
    if any(not np.isfinite(t) or t<times[0] or t>episode.times[-1]+1e-8 for t in snapshots):raise ValueError('Snapshot time outside recorded episode')
    # Check replay before producing a potentially misleading visual artifact.
    audit=episode.audit()
    if not audit['passed']:raise ValueError('Replay audit failed; refusing to render')
    output=Path(output);output.mkdir(parents=True,exist_ok=False);(output/'audit.json').write_text(json.dumps(audit,indent=2)+'\n')
    try:font=ImageFont.truetype('DejaVuSans.ttf',12)
    except OSError:font=ImageFont.load_default()
    footer=82;canvas_size=(width*len(views),height+footer);photo_frames={int(np.argmin(abs(times-t))) for t in snapshots}
    command=['ffmpeg','-hide_banner','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{canvas_size[0]}x{canvas_size[1]}',
             '-r',str(fps),'-i','pipe:0','-an','-c:v','libx264','-preset','fast','-crf','20','-pix_fmt','yuv420p',str(output/'replay.mp4')]
    frame_rows=[]
    with (output/'encoder.log').open('wb') as log,mujoco.Renderer(episode.model,height=height,width=width) as renderer:
        encoder=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,stderr=log)
        try:
            for frame,(requested,index) in enumerate(zip(times,indices)):
                data=episode.restore(int(index));canvas=Image.new('RGB',canvas_size,(20,25,32));draw=ImageDraw.Draw(canvas)
                for tile,name in enumerate(views):
                    renderer.update_scene(data,camera=name);picture=Image.fromarray(renderer.render());canvas.paste(picture,(tile*width,0))
                    draw.rectangle((tile*width,0,(tile+1)*width,20),fill=(20,25,32));draw.text((tile*width+5,2),name,font=font,fill='white')
                    if frame in photo_frames:picture.save(output/f'frame_{frame:05d}_{name}.png')
                uid=int(episode.arrays['update_ids'][index]);update=episode.updates[uid] if uid>=0 else None
                observations=[o for o in update['observations'] if o is not None] if update else []
                ages=[update['arrival_time_s']-o['capture_time_s'] for o in observations if o['capture_time_s'] is not None]
                age=f'{max(ages)*1000:.0f} ms' if ages else 'no pose delivered'
                method=episode.metadata['metadata']['controller'];phase=episode.arrays['phases'][index]
                comparison=episode.metadata['metadata'].get('controller_settings',{}).get('joint_directional') or {}
                if 'comparison_mode' in comparison:method=comparison['comparison_mode']+' (common-model MPC)'
                compute=f"{update['controller_compute_s']*1000:.1f} ms" if update else 'n/a'
                asynchronous=episode.metadata['execution_regime'].startswith('deadline-aware')
                compute_label='loop poll/dispatch' if asynchronous else 'controller update'
                draw.text((6,height+3),f'{method} | sim {episode.times[index]:.3f} s | {phase} | update {uid}',font=font,fill='white')
                draw.text((6,height+23),f'Last tick: {len(observations)} received poses | age {age} | {compute_label} {compute}',font=font,fill='white')
                regime=episode.metadata['execution_regime']
                label='asynchronous deadline execution' if regime.startswith('deadline-aware') else 'physics paused during solves'
                draw.text((6,height+43),f'SIMULATION REPLAY: {label}; playback follows simulated time.',font=font,fill=(255,210,100))
                draw.text((6,height+61),'Rendered views; controller pose observations are synthetic. Truth is evaluator-only.',font=font,fill=(255,210,100))
                encoder.stdin.write(np.asarray(canvas).tobytes())
                if frame in photo_frames:canvas.save(output/f'frame_{frame:05d}_composite.png')
                frame_rows.append(dict(frame=frame,requested_simulation_time_s=float(requested),recorded_time_s=float(episode.times[index]),sample_index=int(index),update_id=uid))
            encoder.stdin.close();code=encoder.wait(timeout=60)
            if code:raise RuntimeError(f'ffmpeg exited with {code}; inspect encoder.log')
        except BaseException:
            if encoder.stdin and not encoder.stdin.closed:encoder.stdin.close()
            if encoder.poll() is None:encoder.terminate()
            encoder.wait(timeout=10)
            (output/'STATUS.json').write_text(json.dumps({'status':'incomplete_render'})+'\n')
            raise
    with (output/'frames.csv').open('w') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(frame_rows[0]));writer.writeheader();writer.writerows(frame_rows)
    metadata=dict(status='finished',source_recording_sha256=sha256(episode.path/'recording.json'),fps=fps,frames=len(frame_rows),views=list(views),
                  renderer_source_sha256=sha256(Path(__file__)),mujoco_version=mujoco.__version__,
                  tile_width=width,tile_height=height,snapshot_requested_times_s=list(snapshots),video_sha256=sha256(output/'replay.mp4'),
                  interpolation='none; last recorded state at/before each requested frame time',execution_regime=episode.metadata['execution_regime'])
    (output/'render.json').write_text(json.dumps(metadata,indent=2)+'\n')
    return metadata


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('recording',type=Path);parser.add_argument('--render',type=Path)
    parser.add_argument('--fps',type=float,default=30);parser.add_argument('--width',type=int,default=320);parser.add_argument('--height',type=int,default=240)
    parser.add_argument('--views',nargs='+',default=['overview','top','wrist_rgbd']);parser.add_argument('--snapshots',nargs='*',type=float,default=[])
    args=parser.parse_args();episode=RecordedEpisode(args.recording)
    result=render(episode,args.render,fps=args.fps,width=args.width,height=args.height,views=args.views,snapshots=args.snapshots) if args.render else episode.audit()
    print(json.dumps(result,indent=2))
    if not args.render and not result['passed']:raise SystemExit(1)


if __name__=='__main__':main()
