"""Co-mounted visible and depth projections for the two fixed rear cameras."""
import math

from world import add, box, mul, offset, rpy, sensor
from realistic_robot import cylinder


def add_rear_cameras(base, control, spec, profile, scene, frames, prefix, render_cameras):
    width = round(spec['width']*profile['scale'])
    height = round(spec['height']*profile['scale'])
    if min(width, height) < 2:
        raise ValueError('invalid rear simulation resolution')
    ir = spec['ir']
    if (not all(math.isfinite(x) for x in ir.values()) or
            not 0 <= ir['diffuse_reflectance'] <= 1 or ir['range'] <= 0 or
            ir['distance_scale_m'] <= 0 or min(ir['exposure'], ir['beam_exponent'],
                                               ir['air_attenuation_per_m']) < 0):
        raise ValueError('invalid synthetic IR model parameters')
    h, v = [math.radians(spec[k]) for k in ('horizontal_fov_deg','vertical_fov_deg')]
    if not all(0 < angle < math.pi for angle in (h,v)):
        raise ValueError('invalid rear field of view')
    fx, fy = width/(2*math.tan(h/2)), height/(2*math.tan(v/2))
    spec['intrinsics'] = dict(width=width, height=height, fx=fx, fy=fy, cx=(width-1)/2, cy=(height-1)/2)
    for level in ('upper','lower'):
        label = 'rear_'+level
        mount = spec[level]
        if mount['mode'] not in ('white','ir','off'):
            raise ValueError('invalid rear illumination mode')
        add(control, label+'_mode', mount['mode'])
        pos = mount['position']
        yaw, pitch = [math.radians(mount[k]) for k in ('yaw_deg','down_deg')]
        c,s,a,b = math.cos(yaw),math.sin(yaw),math.cos(pitch),math.sin(pitch)
        rot = [c*a,-s,c*b, s*a,c,s*b, -b,0,a]
        optical_rot = mul(rot, [0,0,1,-1,0,0,0,-1,0])
        frames['sim_'+label+'_optical'] = list(pos)+rpy(optical_rot)
        pose = [*pos,0,pitch,yaw]
        # The housing and cover glass lie behind the optical plane.
        body = offset(pos,rot,[-.079,0,0])
        box(base,label+'_housing', [*body,0,pitch,yaw], (.142,.074,.069), '.38 .39 .37 1')
        lens = offset(pos,rot,[-.004,0,0])
        cylinder(base,label+'_lens', [*lens,0,math.pi/2+pitch,yaw], .018,.005,'.045 .060 .065 1',True)
        post_base = .67
        box(base,label+'_mount', (body[0],body[1],(body[2]+post_base)/2,0,0,0),
            (.029,.038,body[2]-post_base), '.18 .185 .18 1')
        for side in (-1,1):
            emitter = offset(pos,rot,[-.006,side*.026,0])
            cylinder(base, label+f'_emitter_{side}', [*emitter,0,math.pi/2+pitch,yaw],
                     .008,.004,'.63 .61 .49 1')
        lamp = add(base,'light',type='spot',name=label+'_white')
        add(lamp,'pose',[*offset(pos,rot,[.003,.026,0]),0,0,0])
        add(lamp,'direction',(rot[0],rot[3],rot[6]))
        add(lamp,'diffuse',(1,.94,.84,1))
        add(lamp,'specular',(.23,.22,.20,1))
        white = spec['white']
        add(lamp,'intensity',white['intensity'])
        add(lamp,'light_on',mount['mode']=='white')
        add(lamp,'cast_shadows',white['cast_shadows'])
        att = add(lamp,'attenuation')
        for key in ('range','constant','linear','quadratic'):
            add(att,key,white[key])
        spot = add(lamp,'spot')
        for key in ('inner_angle','outer_angle','falloff'):
            add(spot,key,white[key])
        if not render_cameras:
            continue
        for kind, suffix in (('camera','rgb'),('depth_camera','depth')):
            s = sensor(base,label+'_'+suffix,kind,pose,spec['rate'],prefix+'/'+label+'/'+suffix)
            if kind == 'depth_camera':
                s.find('always_on').text = 'false'
            cam = add(s,'camera')
            add(cam,'horizontal_fov',h)
            im = add(cam,'image')
            add(im,'width',width)
            add(im,'height',height)
            add(im,'format','R8G8B8' if kind=='camera' else 'R_FLOAT32')
            clip = add(cam,'clip')
            add(clip,'near',.035)
            add(clip,'far',spec['ir']['range'] if kind=='depth_camera' else scene['length']+40)
            if kind=='depth_camera' and not scene.get('water_visible',True):
                add(cam,'visibility_mask',0xfffffffd)
            lens_node = add(cam,'lens')
            add(lens_node,'type','gnomonical')
            k = add(lens_node,'intrinsics')
            for key in ('fx','fy','cx','cy'):
                add(k,key,spec['intrinsics'][key])
            add(k,'s',0)
