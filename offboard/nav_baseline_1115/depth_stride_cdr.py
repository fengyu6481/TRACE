"""Exact ROS2 Image CDR stride2 sampling, verified against deserialization."""
import struct,numpy as np
def depth_stride2(raw):
 raw=memoryview(raw);order='<' if raw[1]&1 else '>';u=lambda at:struct.unpack_from(order+'I',raw,at)[0]
 frame_size=u(12);height_at=(16+frame_size+3)&~3;height=u(height_at);width=u(height_at+4);encoding_size=u(height_at+8);encoding_at=height_at+12;encoding=bytes(raw[encoding_at:encoding_at+encoding_size-1]).decode();step_at=(encoding_at+encoding_size+1+3)&~3;step=u(step_at);length_at=step_at+4;length=u(length_at);data_at=length_at+4
 if width!=640 or height!=480 or encoding not in ('16UC1','32FC1') or length!=height*step or data_at+length>len(raw):raise ValueError('unsupported depth CDR geometry')
 item=2 if encoding=='16UC1' else 4;data=np.frombuffer(raw,dtype=np.uint8,count=length,offset=data_at).reshape(height,step)[:,:width*item].reshape(height,width,item);reduced=data[::2,::2].copy().tobytes();head=bytearray(raw[:data_at]);struct.pack_into(order+'II',head,height_at,height//2,width//2);struct.pack_into(order+'II',head,step_at,width//2*item,len(reduced));return bytes(head)+reduced
