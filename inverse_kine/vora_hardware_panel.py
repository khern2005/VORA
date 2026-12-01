"""Stage 10 compact GUI. One serial worker, no repetitive confirmation prompts.

The Initialize action itself represents the operator's assertion that the arm
starts at its supported SLEEP. The controller must still see HOME software
counts and healthy status before enabling working movements. No sensors verify
physical pose, so the GUI does not claim physical verification.
"""
import queue
import threading
import tkinter as tk
from tkinter import ttk
from copy import deepcopy
from pathlib import Path
from vora_controller import RobotController
from vora_forward_kinematics import forward_kinematics
from vora_stage6 import NAMES, read_software_pose
from vora_link import VoraClient


class HardwarePanel(ttk.Frame):
    def __init__(self,parent,app):
        super().__init__(parent,padding=12)
        self.app=app; self.messages=queue.Queue();self.busy=False;self.controls=[]
        self.ctrl=RobotController(Path(__file__).resolve().parent/'vora_live_plans',
                                  log=lambda m:self.messages.put(('log',str(m))))
        self.port=tk.StringVar();self.state=tk.StringVar(value='Disconnected')
        self.pose=tk.StringVar(value='Joint position not available')
        self.info=tk.StringVar(value='Firmware defaults: MOVE 5 RPM · JOG/FIND 2 RPM · Wake/Park 2 RPM')
        self.pick=tk.StringVar();self.place=tk.StringVar()
        self.joint_vars=[tk.StringVar(value='0') for _ in range(5)]
        self.xyz_vars=[tk.StringVar(value='') for _ in range(3)]
        self.pulse=tk.StringVar(value='1500')
        self.snapshot=None
        self._build_live()
        self.recovery_tab=ttk.Frame(self.app.tabs,padding=12)
        self._build_manual(self.recovery_tab)
        self.refresh_ports();self.refresh_locations()
        self.after(100,self.poll)

    def button(self,parent,label,action):
        b=ttk.Button(parent,text=label,command=action)
        b.pack(side='left',padx=(0,7),pady=3)
        self.controls.append(b)
        return b

    def _build_live(self):
        ttk.Label(self,text='Live robot control',font=('Segoe UI',16,'bold')).pack(anchor='w')
        row=ttk.Frame(self);row.pack(fill='x',pady=(5,3))
        ttk.Label(row,text='Pico USB').pack(side='left')
        self.ports=ttk.Combobox(row,textvariable=self.port,width=18)
        self.ports.pack(side='left',padx=8)
        self.button(row,'Refresh',self.refresh_ports)
        self.button(row,'Connect',self.connect)
        self.button(row,'Initialize / Wake',self.initialize)
        self.button(row,'HOME',self.home)
        self.button(row,'SLEEP',self.park)
        self.button(row,'Disconnect',lambda:self.run('Disconnect',self.ctrl.disconnect))
        ttk.Label(self,textvariable=self.state,foreground='#235d83').pack(anchor='w')
        ttk.Label(self,textvariable=self.pose,wraplength=1050).pack(anchor='w')
        ttk.Label(self,textvariable=self.info,foreground='#47636f').pack(anchor='w',pady=(2,6))
        block=ttk.LabelFrame(self,text='Joint positioning (degrees)',padding=8)
        block.pack(fill='x',pady=5)
        r=ttk.Frame(block);r.pack(fill='x')
        for name,v in zip(('Base','Shoulder','Elbow','Wrist','Roll J5'),self.joint_vars):
            area=ttk.Frame(r);area.pack(side='left',padx=(0,12))
            ttk.Label(area,text=name).pack(anchor='w')
            ttk.Entry(area,textvariable=v,width=11).pack()
        self.button(r,'Use live angles',self.copy_joints)
        self.button(r,'MOVE JOINTS',lambda:self.move_fields('joint'))
        block=ttk.LabelFrame(self,text='TCP positioning (millimeters)',padding=8)
        block.pack(fill='x',pady=5)
        r=ttk.Frame(block);r.pack(fill='x')
        for name,v in zip('XYZ',self.xyz_vars):
            ttk.Label(r,text=name).pack(side='left',padx=(0,3))
            ttk.Entry(r,textvariable=v,width=13).pack(side='left',padx=(0,14))
        self.button(r,'Use live TCP',self.copy_xyz)
        self.button(r,'MOVE XYZ',lambda:self.move_fields('xyz'))
        block=ttk.LabelFrame(self,text='Saved positions / transfers',padding=8)
        block.pack(fill='x',pady=5)
        r=ttk.Frame(block);r.pack(fill='x')
        ttk.Label(r,text='From').pack(side='left')
        self.pick_box=ttk.Combobox(r,textvariable=self.pick,width=27,state='readonly')
        self.pick_box.pack(side='left',padx=(6,12))
        ttk.Label(r,text='To').pack(side='left')
        self.place_box=ttk.Combobox(r,textvariable=self.place,width=27,state='readonly')
        self.place_box.pack(side='left',padx=(6,12))
        self.button(r,'MOVE TO',self.move_saved)
        self.button(r,'TRANSFER',self.transfer)
        block=ttk.LabelFrame(self,text='Gripper',padding=8);block.pack(fill='x',pady=5)
        r=ttk.Frame(block);r.pack(fill='x')
        self.button(r,'OPEN',lambda:self.gripper(800))
        self.button(r,'CLOSE',lambda:self.gripper(2500))
        ttk.Entry(r,textvariable=self.pulse,width=10).pack(side='left',padx=(0,6))
        ttk.Label(r,text='µs').pack(side='left',padx=(0,12))
        self.button(r,'SET PULSE',self.custom_grip)
        r=ttk.Frame(self);r.pack(fill='x',pady=5)
        self.button(r,'Capture TCP → Library',lambda:self.capture(False))
        self.button(r,'Capture joints → Library',lambda:self.capture(True))
        self.stop_button=tk.Button(r,text='SOFTWARE STOP',command=self.stop,
                   bg='#b52d28',fg='white',font=('Segoe UI',11,'bold'))
        self.stop_button.pack(side='right',padx=4)
        ttk.Label(self,text='MOVEJ: fast TCP bounding-box checks from FK; no mesh preflight. XYZ/TCP-mode stations still use IK. '
                 'Motor motion is open-loop; SOFTWARE STOP does not disconnect power.',
                 wraplength=1050,foreground='#6b5d49').pack(anchor='w')
        self.log=tk.Text(self,height=7,wrap='word',font=('Consolas',9))
        self.log.pack(fill='both',expand=True,pady=(4,0))

    def _build_manual(self,p):
        ttk.Label(p,text='Manual controls and recovery',font=('Segoe UI',16,'bold')).pack(anchor='w')
        ttk.Label(p,text='JOG/FIND are available while connected, including during normal operation. '
            'They bypass joint working limits. Disable can release holding torque; support the arm.',
            foreground='#7b4c2a',wraplength=1080).pack(anchor='w',pady=(3,7))
        ttk.Label(p,textvariable=self.state,foreground='#235d83').pack(anchor='w')
        ttk.Label(p,textvariable=self.pose,wraplength=1050).pack(anchor='w')
        box=ttk.LabelFrame(p,text='JOG / FIND',padding=10);box.pack(fill='x',pady=8)
        r=ttk.Frame(box);r.pack(fill='x')
        self.manual_joint=tk.StringVar(value='base')
        ttk.Combobox(r,textvariable=self.manual_joint,values=(*NAMES,'wrist_servo'),
                     width=16,state='readonly').pack(side='left',padx=(0,12))
        self.button(r,'JOG −5°',lambda:self.manual('-'))
        self.button(r,'JOG +5°',lambda:self.manual('+'))
        self.button(r,'FIND (+5° / return)',lambda:self.manual('FIND'))
        ttk.Label(box,text='Using the firmware default JOG/FIND speed. No additional arming checkbox.').pack(anchor='w')
        box=ttk.LabelFrame(p,text='Stepper driver enable',padding=10);box.pack(fill='x',pady=8)
        self.enable_labels={}
        for n in NAMES:
            row=ttk.Frame(box);row.pack(fill='x')
            ttk.Label(row,text=n.title(),width=12).pack(side='left')
            label=ttk.Label(row,text='Unknown',width=18);label.pack(side='left')
            self.enable_labels[n]=label
            self.button(row,'ENABLE',lambda j=n:self.enable(j,True))
            self.button(row,'DISABLE',lambda j=n:self.enable(j,False))
        box=ttk.LabelFrame(p,text='HOME / SLEEP / fault',padding=10);box.pack(fill='x',pady=8)
        row=ttk.Frame(box);row.pack(fill='x')
        self.button(row,'Release STOP',lambda:self.run('Release STOP',lambda:self.ctrl.reset_stop(operator_confirmed=True)))
        self.button(row,'Recover to HOME',self.recover_home)
        self.button(row,'Set HOME (re-zero)',self.set_home)
        self.button(row,'Reset SLEEP (current pose)',self.reset_sleep)
        row=ttk.Frame(box);row.pack(fill='x')
        self.button(row,'Initialize / Wake',self.initialize)
        self.button(row,'Park at SLEEP',self.park)
        self.button(row,'Read status',lambda:self.run('Status',self.ctrl.status))
        self.button(row,'Save diagnostics',lambda:self.run('Diagnostics',self.ctrl.save_diagnostics))
        ttk.Label(box,text='Set HOME re-zeros the known physical HOME pose. Reset SLEEP stores the CURRENT supported parking pose without changing HOME or its limits. No additional confirmation dialogs; software counts are not encoder feedback.',
                   wraplength=1050,foreground='#6b5d49').pack(anchor='w')
        box=ttk.LabelFrame(p,text='Servo manual control',padding=10);box.pack(fill='x',pady=8)
        row=ttk.Frame(box);row.pack(fill='x')
        self.wrist_value=tk.StringVar(value='90');self.grip_value=tk.StringVar(value='2500')
        ttk.Label(row,text='Wrist angle').pack(side='left')
        ttk.Entry(row,textvariable=self.wrist_value,width=9).pack(side='left',padx=(4,8))
        self.button(row,'Set wrist',lambda:self.manual_servo('wrist_servo',self.wrist_value))
        ttk.Label(row,text='Gripper µs').pack(side='left',padx=(14,4))
        ttk.Entry(row,textvariable=self.grip_value,width=9).pack(side='left',padx=(0,8))
        self.button(row,'Set gripper',lambda:self.manual_servo('gripper',self.grip_value))
        # STOP must remain clickable even while the command worker has disabled
        # regular actions. The live tab has a second always-available STOP.
        tk.Button(row,text='SOFTWARE STOP',command=self.stop,
                  bg='#b52d28',fg='white',font=('Segoe UI',10,'bold')).pack(side='left',padx=7)
        self.recovery_log=tk.Text(p,height=8,wrap='word',font=('Consolas',9))
        self.recovery_log.pack(fill='both',expand=True,pady=(7,0))

    def line(self,txt):
        for box in (self.log,self.recovery_log):
            box.insert('end',str(txt)+'\n');box.see('end')

    def run(self,kind,fn):
        if self.busy:
            self.line('Already executing; use STOP to interrupt.')
            return
        self.busy=True
        for b in self.controls:b.config(state='disabled')
        self.state.set('Working: '+kind)
        def worker():
            try:
                result=fn()
                s=self.ctrl.status() if self.ctrl.client is not None else None
                self.messages.put(('done',(kind,result,s)))
            except Exception as ex:
                self.messages.put(('error',(kind,str(ex))))
        threading.Thread(target=worker,daemon=True).start()

    def stop(self):
        if self.busy:
            self.ctrl.request_stop()
            self.line('STOP requested; awaiting current serial operation.')
        elif self.ctrl.client is not None:
            self.run('STOP',self.ctrl.stop)
        else:self.line('No Pico connection.')

    def connect(self):
        port=self.port.get().strip()
        if not port:return self.line('Choose the Pico COM/tty port.')
        self.run('Connect',lambda:self.ctrl.connect(port))

    def refresh_ports(self):
        try:
            ports=VoraClient.available_ports()
            self.ports['values']=[p.device for p in ports]
            current=self.port.get()
            if not current:
                self.port.set(VoraClient.choose_port() or (ports[0].device if ports else ''))
        except Exception as e:self.line('Port list: '+str(e))

    def refresh_locations(self):
        vals=sorted(self.app.library['locations'])
        self.pick_box['values']=vals;self.place_box['values']=vals
        if self.pick.get() not in vals:self.pick.set(vals[0] if vals else '')
        if self.place.get() not in vals:self.place.set(vals[min(1,len(vals)-1)] if vals else '')

    def initialize(self):
        # One click starts from known SLEEP, reasserts an existing HOME, or
        # uses preserved-coordinate RECOVER HOME CONFIRM after an eligible fault.
        # There is no additional dialog or separate Confirm Reference action.
        self.run('Initialize / HOME',lambda:self.ctrl.initialize(operator_confirmed=True))

    def home(self):
        self.run('Return HOME',lambda:self.ctrl.move_joints([0]*5,operator_confirmed=True))

    def park(self):
        def work():
            q=self.ctrl._live()
            if any(abs(x)>0.15 for x in q):
                self.ctrl.move_joints([0]*5,operator_confirmed=True)
            return self.ctrl.park(operator_confirmed=True)
        self.run('Park at SLEEP',work)

    def move_fields(self,kind):
        try:
            vals=[float(v.get()) for v in (self.joint_vars if kind=='joint' else self.xyz_vars)]
        except ValueError:return self.line('Enter numeric target coordinates.')
        if kind=='joint':self.run('Move joints',lambda:self.ctrl.move_joints(vals,operator_confirmed=True))
        else:self.run('Move XYZ',lambda:self.ctrl.move_xyz(vals,operator_confirmed=True))

    def move_saved(self):
        loc=self.pick.get()
        if not loc:return self.line('Select a saved location.')
        lib=deepcopy(self.app.library)
        self.run('Move to '+loc,lambda:self.ctrl.move_location(lib,loc,operator_confirmed=True))

    def transfer(self):
        a,b=self.pick.get(),self.place.get()
        if not a or not b:return self.line('Select pickup and placement stations.')
        lib=deepcopy(self.app.library)
        self.run('Transfer '+a+' → '+b,lambda:self.ctrl.transfer(lib,a,b,operator_confirmed=True))

    def gripper(self,pulse):
        self.run('Gripper',lambda:self.ctrl.gripper(float(pulse),operator_confirmed=True))

    def custom_grip(self):
        try:self.gripper(float(self.pulse.get()))
        except ValueError:self.line('Enter numeric gripper pulse in µs.')

    def manual(self,action):
        joint=self.manual_joint.get()
        self.run('Manual '+action+' '+joint,lambda:self.ctrl.manual_motion(joint,action,operator_confirmed=True))

    def manual_servo(self,joint,var):
        try:v=float(var.get())
        except ValueError:return self.line('Invalid servo target.')
        def work():
            # In a known working pose use the normal planned command path.
            if joint=='wrist_servo' and self.ctrl.verified:
                q=list(self.ctrl._live());q[4]=v-90
                return self.ctrl.move_joints(q,operator_confirmed=True)
            if joint=='gripper' and self.ctrl.verified:
                return self.ctrl.gripper(v,operator_confirmed=True)
            return self.ctrl.recovery_servo(joint,v,operator_confirmed=True)
        self.run('Manual servo '+joint,work)

    def enable(self,joint,enabled):
        self.run(('ENABLE ' if enabled else 'DISABLE ')+joint.upper(),
                 lambda:self.ctrl.set_stepper_enabled(joint,enabled))

    def set_home(self):
        # This button asserts the operator has ALREADY physically placed the
        # arm at calibrated HOME. Never use it as a movement-to-HOME command.
        def work():
            result=self.ctrl.set_home_reference(operator_confirmed=True,manual_rezero=True)
            sleep=self.ctrl.status()['sleep']
            if not sleep.get('set'):
                self.messages.put(('log','Firmware SLEEP not available; do not attempt parking until the configured startup/recovery reference is restored.'))
            else:self.messages.put(('log','Firmware-calibrated SLEEP preserved/restored.'))
            return result
        self.run('Set HOME',work)

    def reset_sleep(self):
        # Save only SLEEP from current known, supported pose. HOME and
        # its working limits remain unchanged; an active Pico fault must
        # first be cleared through Initialize or manual Set HOME.
        self.run('Reset SLEEP', self.ctrl.reset_sleep_reference)

    def recover_home(self):
        def work():
            return self.ctrl.set_home_reference(operator_confirmed=True)
        self.run('Recover HOME',work)

    def copy_joints(self):
        q=self.ctrl.last_pose
        if q is None:return self.line('No referenced software pose available.')
        for v,x in zip(self.joint_vars,q):v.set(f'{x:.3f}')

    def copy_xyz(self):
        q=self.ctrl.last_pose
        if q is None:return self.line('No referenced software pose available.')
        for v,x in zip(self.xyz_vars,forward_kinematics(q)):v.set(f'{x:.3f}')

    def capture(self,joints):
        q=self.ctrl.last_pose
        if q is None or not self.ctrl.verified:
            return self.line('No current referenced software pose to save.')
        editor=self.app.editor;editor.new()
        if joints:
            editor.vars['mode'].set('joints')
            editor.vars['joints'].set(', '.join(f'{x:.3f}' for x in q))
            editor.compute_tcp()
        else:
            for n,x in zip(('x','y','z'),forward_kinematics(q)):
                editor.vars[n].set(f'{x:.3f}')
            editor.vars['roll'].set(f'{q[4]:.3f}')
        self.app.tabs.select(self.app.library_tab)
        self.app.notice('Captured software pose. Assign a station ID and save.')

    def _display_status(self,status):
        if not status:
            self.state.set('Disconnected');self.pose.set('No live position')
            for label in self.enable_labels.values():label.config(text='Unknown')
            return
        motion=status.get('motion',{})
        fault=motion.get('fault')
        state=('FAULT: '+str(fault) if fault else
               'READY (software-referenced)' if self.ctrl.verified else
               'CONNECTED — reference not established')
        self.state.set(state)
        joints=status.get('joints',{})
        try:
            a=[round(joints[n]['angle'],2) for n in NAMES]
            a.append(round(status['wrist_servo'].get('commanded_angle_deg',90)-90,2))
            self.pose.set('J1–J5: '+str(a)+' deg  |  Gripper: '+str(status['gripper'].get('current_pulse_us'))+' µs')
        except Exception:self.pose.set('Status available; joint fields incomplete')
        for name,label in self.enable_labels.items():
            j=joints.get(name,{})
            label.config(text=('ENABLED' if j.get('enabled') else 'DISABLED')+(' / STOP' if j.get('stopped') else ''))
        self.info.set(f'Active speeds: move {self.ctrl.motion_rpm:g} RPM · manual {self.ctrl.manual_rpm:g} RPM · park {self.ctrl.park_rpm:g} RPM (from Pico/defaults)')

    def poll(self):
        try:
            while True:
                tag,payload=self.messages.get_nowait()
                if tag=='log':self.line(payload);continue
                self.busy=False
                for b in self.controls:b.config(state='normal')
                if tag=='error':
                    name,reason=payload
                    self.line('FAILED '+name+': '+reason)
                    self.state.set('Error: '+reason)
                else:
                    name,result,status=payload
                    self._display_status(status)
                    self.line('COMPLETE '+name+' (software controller result)')
        except queue.Empty:pass
        self.after(100,self.poll)
