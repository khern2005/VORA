"""VORA Stage 10 position library and compact Control Center.

A saved pose can use TCP/IK or exact joint angles and optional ordered phases.
All transfers and motor commands run from the Live Robot Control tab.
"""
from copy import deepcopy
from datetime import datetime
import queue
import re
import sys
import threading
from pathlib import Path

try:
    import tkinter as tk
    from tkinter import ttk, messagebox
except ImportError:
    raise SystemExit('Tkinter unavailable. Use vora_location_cli.py on a headless Pi.')

from vora_keepout import is_in_keepout
from vora_forward_kinematics import forward_kinematics
from vora_stage6 import check_limits
from vora_position_library import (DEFAULT_LIBRARY,display_entry,load_library,
                                   remove_location,save_library,set_location)
from vora_task_planner import build_task,export_task,_lua_path
from vora_task_sequence import make_sequence,export_sequence

ROOT=Path(__file__).resolve().parent
OUTPUT=ROOT/'vora_task_output'
TCP_LUA=("local sim=require('sim'); local p=sim.getObjectPosition("
         "sim.getObject('/VORA_TCP'),sim.getObject('/VORA_base')); "
         "print(string.format('X=%.2f Y=%.2f Z=%.2f',"
         "p[1]*1000,p[2]*1000,p[3]*1000))")
NUMBER=r'[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?'


def parse_xyz_text(s):
    axis={}
    for name in 'XYZ':
        m=re.search(r'(?<![a-zA-Z])'+name+r'\s*[:=]\s*('+NUMBER+r')',s,re.I)
        if m: axis[name]=float(m.group(1))
    if len(axis)==3: return [axis[c] for c in 'XYZ']
    pieces=re.split(r'[,\s;]+',s.strip(' []()'))
    if len(pieces)==3: return [float(v) for v in pieces]
    raise ValueError('Paste X=100 Y=20 Z=500, or 100,20,500')


def parse_joint_text(value):
    """Accept comma-separated or space-separated J1..J5 in degrees."""
    if not value.strip():
        return None
    parts = re.split(r'[,;\s]+', value.strip())
    return list(check_limits([float(p) for p in parts], 'saved joint angles'))



class LocationEditor(ttk.Frame):
    def __init__(self,parent,app):
        super().__init__(parent,padding=8)
        self.app=app
        self.selected_id=None
        ttk.Label(self,text='All locations — select any as pickup or placement',
                  font=('Segoe UI',11,'bold')).pack(anchor='w',pady=(0,5))
        tr=ttk.Frame(self);tr.pack(fill='both',expand=True)
        cols=('name','mode','xyz','joints','hover','roll','close','open')
        self.tree=ttk.Treeview(tr,columns=cols,show='tree headings',height=10,selectmode='browse')
        self.tree.heading('#0',text='ID');self.tree.column('#0',width=145,stretch=False)
        for name,title,width in [('name','Label',165),('xyz','TCP X,Y,Z (mm)',220),
                                 ('mode','Target',78),('joints','J1–J5 (°)',200),
                                 ('hover','Approach +Z',92),('roll','J5 roll',70),
                                 ('close','Close µs',75),('open','Open µs',75)]:
            self.tree.heading(name,text=title);self.tree.column(name,width=width)
        sy=ttk.Scrollbar(tr,orient='vertical',command=self.tree.yview)
        self.tree.configure(yscrollcommand=sy.set)
        self.tree.pack(side='left',fill='both',expand=True)
        sy.pack(side='right',fill='y')
        self.tree.bind('<<TreeviewSelect>>',self.load_selected)

        frame=ttk.LabelFrame(self,text='Edit / add station (TCP coordinates in VORA_base)',padding=9)
        frame.pack(fill='x',pady=(7,0))
        self.vars={n:tk.StringVar() for n in ('id','label','x','y','z','hover','roll','close','open','mode',
                                                     'joints','approach_joints','approach_order','contact_order','retract_order')}
        row=ttk.Frame(frame);row.pack(fill='x')
        self.field(row,'ID',self.vars['id'],17)
        self.field(row,'Display name',self.vars['label'],30)
        self.field(row,'Approach +Z (mm)',self.vars['hover'],15)
        self.field(row,'J5 wrist roll (°)',self.vars['roll'],14)
        row2=ttk.Frame(frame);row2.pack(fill='x',pady=(6,0))
        for name in ('x','y','z'):
            self.field(row2,name.upper()+' (mm)',self.vars[name],14)
        self.field(row2,'Close pulse (µs)',self.vars['close'],16)
        self.field(row2,'Open pulse (µs)',self.vars['open'],16)
        pose_row=ttk.Frame(frame);pose_row.pack(fill='x',pady=(6,0))
        ttk.Label(pose_row,text='Target definition').pack(side='left')
        ttk.Combobox(pose_row,textvariable=self.vars['mode'],values=('tcp','joints'),state='readonly',width=12).pack(side='left',padx=6)
        self.field(pose_row,'Joint target J1,J2,J3,J4,J5 (°)',self.vars['joints'],38)
        ttk.Button(pose_row,text='Compute TCP from joints',command=self.compute_tcp).pack(side='left',padx=4)
        self.show_advanced=tk.BooleanVar(value=False)
        ttk.Checkbutton(frame,text='Show optional approach pose and joint sequencing',
                        variable=self.show_advanced,command=self.toggle_advanced).pack(anchor='w',pady=(8,0))
        self.advanced_frame=ttk.Frame(frame)
        ttk.Label(self.advanced_frame,text='Optional approach joint pose and ordered MOVEJ groups; blank means simultaneous joint movement.',
                  foreground='#296286').pack(anchor='w',pady=(2,0))
        ap_row=ttk.Frame(self.advanced_frame);ap_row.pack(fill='x',pady=(2,0))
        self.field(ap_row,'Approach J1,J2,J3,J4,J5 (optional)',self.vars['approach_joints'],40)
        pattern_row=ttk.Frame(self.advanced_frame);pattern_row.pack(fill='x',pady=(4,0))
        for title,key in [('Approach order','approach_order'),('Contact order','contact_order'),('Retract order','retract_order')]:
            self.field(pattern_row,title,self.vars[key],28)
        ttk.Label(self.advanced_frame,text='Example: base > shoulder+elbow > wrist  ("+" = simultaneous, ">" = sequential).',
                  wraplength=1000).pack(anchor='w')
        ttk.Label(frame,text='Notes (optional)').pack(anchor='w',pady=(7,0))
        self.note=tk.Text(frame,height=2,wrap='word',font=('Segoe UI',9))
        self.note.pack(fill='x')
        buttons=ttk.Frame(frame);buttons.pack(fill='x',pady=(8,0))
        for text,fn in [('New',self.new),('Save / Update',self.save),
                        ('Duplicate',self.duplicate),('Delete',self.delete),
                        ('Paste TCP XYZ',self.paste_xyz)]:
            ttk.Button(buttons,text=text,command=fn).pack(side='left',padx=(0,8))
        self.new()
        self.refresh()

    def toggle_advanced(self):
        if self.show_advanced.get():
            self.advanced_frame.pack(fill='x',before=self.note,pady=(3,3))
        else:
            self.advanced_frame.pack_forget()

    @staticmethod
    def field(row,name,var,width):
        f=ttk.Frame(row);f.pack(side='left',padx=(0,10))
        ttk.Label(f,text=name).pack(anchor='w')
        ttk.Entry(f,textvariable=var,width=width).pack(anchor='w')

    def refresh(self,selection=None):
        if selection is None: selection=self.selected_id
        self.tree.delete(*self.tree.get_children())
        for key,item in sorted(self.app.library['locations'].items()):
            self.tree.insert('', 'end',iid=key,text=key,
                values=(item['label'],item.get('pose_mode','tcp'), ', '.join(f'{v:g}' for v in item['tcp_xyz_mm']),
                        ', '.join(f'{v:g}' for v in item['joint_angles_deg']) if item.get('joint_angles_deg') else 'IK',
                        f'{item["approach_z_mm"]:g}',f'{item["wrist_roll_deg"]:g}',
                        item['gripper_close_us'],item['gripper_open_us']))
        if selection and self.tree.exists(selection):
            self.tree.selection_set(selection);self.tree.see(selection)

    def load_selected(self,_event=None):
        selected=self.tree.selection()
        if not selected: return
        key=selected[0];rec=self.app.library['locations'][key]
        self.selected_id=key
        self.vars['id'].set(key)
        self.vars['label'].set(rec['label'])
        self.vars['mode'].set(rec.get('pose_mode','tcp'))
        for key,jsonkey in [('joints','joint_angles_deg'),('approach_joints','approach_joint_angles_deg')]:
            angles=rec.get(jsonkey)
            self.vars[key].set(', '.join(f'{v:g}' for v in angles) if angles is not None else '')
        for key in ('approach_order','contact_order','retract_order'):
            self.vars[key].set(rec.get(key,''))
        for n,v in zip(('x','y','z'),rec['tcp_xyz_mm']): self.vars[n].set(f'{v:g}')
        for v,name in [('hover','approach_z_mm'),('roll','wrist_roll_deg'),
                       ('close','gripper_close_us'),('open','gripper_open_us')]:
            self.vars[v].set(f'{rec[name]:g}')
        self.note.delete('1.0','end');self.note.insert('1.0',rec.get('note',''))

    def new(self):
        self.selected_id=None
        for name,v in self.vars.items():
            v.set({'mode':'tcp','hover':'50','roll':'0','close':'2500','open':'800'}.get(name,''))
        self.note.delete('1.0','end')
        for row in self.tree.selection(): self.tree.selection_remove(row)

    def compute_tcp(self):
        try:
            q=parse_joint_text(self.vars['joints'].get())
            if q is None:
                raise ValueError('Enter five joint angles first')
            xyz=forward_kinematics(q)
            for name,v in zip(('x','y','z'),xyz): self.vars[name].set(f'{v:.3f}')
            self.vars['roll'].set(f'{q[4]:g}')
            self.app.notice('TCP calculated from saved joint angles; software estimate, not an encoder measurement.')
        except (ValueError,TypeError) as e: messagebox.showerror('Joint pose',str(e))

    def _record(self):
        key=self.vars['id'].get().strip()
        if self.selected_id and key!=self.selected_id:
            raise ValueError('To create a new ID, select New or Duplicate first.')
        mode=self.vars['mode'].get()
        joints=parse_joint_text(self.vars['joints'].get()) if mode=='joints' else None
        if mode=='joints' and joints is None:
            raise ValueError('Joint mode requires J1–J5')
        if joints is not None:
            xyz=list(forward_kinematics(joints))
            roll=joints[4]
            for name,v in zip(('x','y','z'),xyz): self.vars[name].set(f'{v:.3f}')
            self.vars['roll'].set(f'{roll:g}')
        else:
            xyz=[float(self.vars[n].get()) for n in ('x','y','z')]
            roll=float(self.vars['roll'].get())
        approach=parse_joint_text(self.vars['approach_joints'].get())
        return key,{'label':self.vars['label'].get().strip(),
                    'pose_mode':mode,
                    'tcp_xyz_mm':xyz,
                    'joint_angles_deg':joints,
                    'approach_joint_angles_deg':approach,
                    'approach_order':self.vars['approach_order'].get().strip(),
                    'contact_order':self.vars['contact_order'].get().strip(),
                    'retract_order':self.vars['retract_order'].get().strip(),
                    'approach_z_mm':float(self.vars['hover'].get()),
                    'wrist_roll_deg':roll,
                    'gripper_close_us':float(self.vars['close'].get()),
                    'gripper_open_us':float(self.vars['open'].get()),
                    'note':self.note.get('1.0','end-1c').strip()}

    def save(self):
        try:
            key,rec=self._record()
            changed=set_location(self.app.library,key,rec)
            save_library(changed,self.app.library_path)
            self.app.library=changed
            self.selected_id=key
            self.app.refresh_all()
            p=rec['tcp_xyz_mm'];hover=[p[0],p[1],p[2]+rec['approach_z_mm']]
            if is_in_keepout(p) or is_in_keepout(hover):
                messagebox.showwarning('Saved but restricted',
                  'This station was saved, but its TCP or approach enters the configured excluded TCP box. The planner will reject that transfer.')
            self.app.notice(f'Saved {key}. Library backup updated.')
        except (OSError,TypeError,ValueError) as e: messagebox.showerror('Save failed',str(e))

    def duplicate(self):
        if not self.selected_id:
            messagebox.showinfo('Duplicate','Select an entry first.');return
        key=self.selected_id+'_copy';n=2
        while key in self.app.library['locations']:
            key=self.selected_id+f'_copy{n}';n+=1
        self.selected_id=None
        self.vars['id'].set(key)
        self.vars['label'].set(self.vars['label'].get()+' copy')
        for row in self.tree.selection(): self.tree.selection_remove(row)

    def delete(self):
        if not self.selected_id: return
        key=self.selected_id
        if not messagebox.askyesno('Delete station',f'Delete {key}? A backup of the previous library will be kept.'):
            return
        try:
            new=remove_location(self.app.library,key)
            save_library(new,self.app.library_path)
            self.app.library=new
            self.new();self.app.refresh_all();self.app.notice('Deleted '+key)
        except (OSError,ValueError) as e: messagebox.showerror('Delete failed',str(e))

    def paste_xyz(self):
        try:
            xyz=parse_xyz_text(self.clipboard_get())
            for k,v in zip(('x','y','z'),xyz): self.vars[k].set(f'{v:g}')
            self.vars['mode'].set('tcp');self.vars['joints'].set('')
            self.app.notice('TCP XYZ pasted in TCP/IK mode. Update name, roll and gripper pulses as needed.')
        except (ValueError,tk.TclError) as e: messagebox.showerror('Clipboard error',str(e))


class PositionManager(tk.Tk):
    """Stage 10: station editor and compact two-mode robot control."""
    def __init__(self, library_path=DEFAULT_LIBRARY):
        super().__init__()
        self.title('VORA Stage 10.3 — Robot Control Center')
        self.geometry('1190x790')
        self.minsize(925,680)
        self.library_path=Path(library_path)
        self.library=load_library(self.library_path)
        self.tabs=ttk.Notebook(self)
        self.tabs.pack(fill='both',expand=True)
        self.library_tab=ttk.Frame(self.tabs)
        self.tabs.add(self.library_tab,text='Position Library')
        header=ttk.Frame(self.library_tab,padding=(12,8,12,0));header.pack(fill='x')
        ttk.Label(header,text='Saved locations',font=('Segoe UI',16,'bold')).pack(side='left')
        ttk.Button(header,text='Refresh',command=self.refresh_all).pack(side='right',padx=5)
        self.editor=LocationEditor(self.library_tab,self)
        self.editor.pack(fill='both',expand=True,padx=7,pady=5)
        # No offline Build Transfers panel: all movement/transfer controls are live.
        footer=ttk.Frame(self.library_tab,padding=(10,4,10,8));footer.pack(fill='x')
        self.status=tk.StringVar(value='All saved positions can be pickups or destinations.')
        ttk.Label(footer,textvariable=self.status,foreground='#296286',wraplength=1100).pack(anchor='w')
        from vora_hardware_panel import HardwarePanel
        self.hardware=HardwarePanel(self.tabs,self)
        self.tabs.add(self.hardware,text='Live Robot Control')
        self.tabs.add(self.hardware.recovery_tab,text='Manual / Recovery')
        self.tabs.bind('<<NotebookTabChanged>>',lambda e:self.hardware.refresh_locations())
        self.protocol('WM_DELETE_WINDOW',self.close_app)

    def refresh_all(self):
        self.editor.refresh()
        if hasattr(self,'hardware'):self.hardware.refresh_locations()

    def notice(self,message):self.status.set(str(message))
    def log_line(self,message):self.notice(message)
    def copy_tcp(self):
        self.clipboard_clear();self.clipboard_append(TCP_LUA)
        self.notice('CoppeliaSim TCP query copied; run in simulation console.')

    def close_app(self):
        if self.hardware.busy:
            self.notice('Motion active. Press SOFTWARE STOP and wait before closing.')
            self.tabs.select(self.hardware)
            return
        if self.hardware.ctrl.client is not None:
            try:self.hardware.ctrl.disconnect()
            except Exception as e:
                self.notice('Disconnect failed: '+str(e));return
        self.destroy()


def main():
    import argparse
    ap=argparse.ArgumentParser(description='VORA Stage 10 Control Center')
    ap.add_argument('--library',default=str(DEFAULT_LIBRARY))
    args=ap.parse_args()
    main_window=PositionManager(args.library)
    main_window.mainloop()

if __name__=='__main__':main()
