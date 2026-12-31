# SPDX-License-Identifier: AGPL-3.0-or-later
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageTk
import os
import queue
import subprocess
import sys
import threading
import time
from capture import Session, PRESETS, DIRECT, HERE, build
from fusion import priority


class LaserApp:
    def __init__(self,root):
        self.root=root
        self.current=None
        self.events=queue.Queue()
        self.busy=False
        self.closing=False
        self.roi=None
        self.anchor=None
        self.result=None
        root.title('Inspire Fusion  /  Laser scanner')
        root.configure(bg='#0e212b')
        root.resizable(False,False)
        root.protocol("WM_DELETE_WINDOW",self.close)
        style=ttk.Style()
        style.theme_use('clam')
        style.configure('.',font=('Segoe UI',10),background='#0e212b',foreground='#dfedf0')
        style.configure('TButton',padding=(9,6),background='#244853',borderwidth=0)
        style.map('TButton',background=[('active','#325f6d'),('disabled','#1c3540')],foreground=[('disabled','#81949d')])
        style.configure('Accent.TButton',background='#64e0bf',foreground='#0d2a2e',font=('Segoe UI Semibold',10))
        style.map('Accent.TButton',background=[('active','#93f6de'),('disabled','#1c3540')])
        style.configure('TCheckbutton',indicatorbackground='#64e0bf')
        style.map('TCheckbutton',background=[('active','#0e212b')])
        style.configure('TCombobox',padding=4)
        style.map('TCombobox',fieldbackground=[('readonly','#e7f2f4')],foreground=[('readonly','#132934')])
        wrap=ttk.Frame(root,padding=(18,12))
        wrap.pack()
        head=ttk.Frame(wrap)
        head.pack(fill='x',pady=(0,10))
        ttk.Label(head,text='Laser scanner',font=('Segoe UI Semibold',18)).pack(side='left')
        self.phase=ttk.Label(head,text='USB   /   INSPIRE 2',foreground='#64e0bf')
        self.phase.pack(side='right')
        body=ttk.Frame(wrap)
        body.pack()
        left=ttk.Frame(body)
        left.pack(side='left')
        self.canvas=tk.Canvas(left,width=640,height=512,bg='#08141c',highlightthickness=0,cursor='crosshair')
        self.canvas.pack()
        self.canvas.create_text(320,221,text='Connect the INSPIRE 2 by USB',font=('Segoe UI Semibold',16),fill='#d7ecee')
        self.canvas.create_text(320,268,text='Close Revo Scan and choose Start preview.\nKeep five or more markers visible on the moving fixture.',
                                font=('Segoe UI',11),justify='center',fill='#9fbfc9')
        self.canvas.bind('<ButtonPress-1>',self.begin)
        self.canvas.bind('<B1-Motion>',self.crop)
        self.canvas.bind('<ButtonRelease-1>',self.crop)
        self.canvas.bind('<Button-3>',self.clear)
        self.readout=ttk.Label(left,text='Drag a box to keep just the part. Right-click to clear. Markers use the full view.')
        self.readout.pack(anchor='w',pady=(7,0))
        side=ttk.Frame(body,width=292,height=540)
        side.pack(side='right',padx=(16,0))
        side.pack_propagate(False)
        def row():
            line=ttk.Frame(side)
            line.pack(fill='x',pady=(0,6))
            return line
        def choice(parent,values,default,width=7):
            control=ttk.Combobox(parent,values=values,state='readonly',width=width)
            control.set(default)
            control.pack(side='left',expand=True,fill='x')
            return control
        def button(parent,text,cmd,primary=False):
            b=ttk.Button(parent,text=text,command=cmd,style='Accent.TButton' if primary else 'TButton')
            b.pack(side='left',fill='x',expand=True,padx=1)
            return b
        self.mode=choice(row(),PRESETS,PRESETS[0],22)
        line=row()
        ttk.Label(line,text='Depth (mm)   ').pack(side='left')
        self.near=choice(line,list(range(200,400,10)),200,4)
        self.far=choice(line,list(range(210,401,10)),400,4)
        self.connect=button(row(),'Start preview',self.start,True)
        line=row()
        self.record=button(line,'Scan',self.toggle,True)
        self.finish=button(line,'Stop and save',self.stop)
        self.metrics=ttk.Label(row(),text='0 frames   /   0 points',foreground='#67e1c6')
        self.metrics.pack(anchor='w')
        ttk.Separator(side).pack(fill='x',pady=9)
        ttk.Label(row(),text='Laser captures',font=('Segoe UI Semibold',12)).pack(side='left')
        self.files=choice(row(),[],'',22)
        self.files.bind('<<ComboboxSelected>>',lambda _:self.reset_result())
        line=row()
        self.cloud=button(line,'View points',self.points)
        button(line,'Open folder',self.folder)
        line=row()
        ttk.Label(line,text='Grid (mm)  ').pack(side='left')
        self.pitch=choice(line,['0.12','0.15','0.18','0.20','0.25','0.30','0.40'],'0.20',5)
        ttk.Label(line,text='  Support  ').pack(side='left')
        self.support=choice(line,[1,2,3,5,8],2,3)
        self.cut=tk.BooleanVar()
        self.largest=tk.BooleanVar()
        self.smooth=tk.BooleanVar()
        for var,label in [(self.cut,'Remove flat marker table + 1 mm'),(self.largest,'Keep largest surface only'),(self.smooth,'Smooth after fusion')]:
            ttk.Checkbutton(row(),text=label,variable=var).pack(anchor='w')
        line=row()
        self.make=button(line,'Build mesh',self.mesh,True)
        self.view=button(line,'View mesh',lambda:self.show(self.result))
        self.note=tk.StringVar(value='Green points show matched stripes. Orange circles show stereo markers.')
        ttk.Label(wrap,textvariable=self.note,wraplength=935,foreground='#a9cdd5').pack(anchor='w',pady=(10,0))
        self.refresh()
        self.state()
        root.after(32,self.poll)

    def refresh(self):
        self.scans=sorted(DIRECT.glob('Laser_*.npz'),reverse=True)
        self.files['values']=[p.stem.split('_',1)[1].rsplit('_',1)[0] for p in self.scans]
        if self.scans:self.files.current(0)
        self.reset_result()

    def reset_result(self):
        self.result=None
        self.view.config(state='disabled')

    def state(self):
        for button in (self.connect,self.cloud,self.make,self.view,self.record,self.finish):
            button.config(state='disabled')
        for field in (self.mode,self.near,self.far,self.files):
            field.config(state='disabled' if self.busy else 'readonly')
        if self.current:
            self.finish.config(state='normal')
        if not self.busy:
            self.connect.config(state='normal')
            if self.scans:
                self.cloud.config(state='normal')
                self.make.config(state='normal')
            if self.result:self.view.config(state='normal')

    def begin(self,event):
        self.anchor=(event.x,event.y)

    def crop(self,event):
        if not self.anchor:return
        x,y=self.anchor
        a,b=sorted((x,max(0,min(event.x,640))))
        c,d=sorted((y,max(0,min(event.y,512))))
        if b-a>=10 and d-c>=10:
            self.roi=(a,c,b,d)
            if self.current:self.current.roi=self.roi
            self.box()

    def box(self):
        self.canvas.delete('box')
        if self.roi:self.canvas.create_rectangle(*self.roi,outline='#ffce70',width=2,tags='box')

    def clear(self,event):
        self.roi=None
        if self.current:self.current.roi=None
        self.box()

    def start(self):
        try:s=Session(self.mode.get(),int(self.near.get()),int(self.far.get()))
        except ValueError as e:
            self.note.set(str(e));return
        self.current=s
        s.roi=self.roi
        self.busy=True
        self.state()
        self.phase.config(text='Starting cameras…')
        self.record.config(text='Scan')
        self.note.set('Keep the part and all tracking markers rigidly connected. Start with slow motion.')
        self.metrics.config(text='0 frames   /   0 points')
        self.t0=None
        self.last_count=0
        self.rate=0.
        def worker():
            message='Preview stopped. No frames recorded.'
            try:s.run()
            except Exception as exc:message=str(exc)
            try:
                if s.frames:
                    dest=s.export()
                    message=f"Saved {dest.stem}   /   {len(s.frames):,} frames   /   {s.stats['rejected']:,} rejected. Check coverage before meshing. " + (message if not message.startswith('Preview stopped') else '')
            except Exception as exc:message=str(exc)
            self.events.put((message,None))
        threading.Thread(target=worker).start()

    def toggle(self):
        s=self.current
        if not s:return
        if s.record.is_set():
            s.record.clear()
            self.record.config(text='Resume')
        else:
            s.record.set()
            self.record.config(text='Pause')

    def stop(self):
        if self.current:
            self.current.stop.set()
            self.record.config(state='disabled')
            self.finish.config(state='disabled')
            self.phase.config(text='Stopping…')

    def poll(self):
        s=self.current
        if s and not s.preview.empty() and not s.stop.is_set():
            img,count,n,lines,ok=s.preview.get()
            self.pic=ImageTk.PhotoImage(Image.fromarray(img))
            self.canvas.delete('all')
            self.canvas.create_image(0,0,anchor='nw',image=self.pic)
            self.box()
            now=time.monotonic()
            if self.t0 is None:self.t0=now
            if now-self.t0>.7:
                self.rate=(s.stats['processed']-self.last_count)/(now-self.t0)
                self.t0=now
                self.last_count=s.stats['processed']
            self.record.config(state='normal')
            state='Preview' if not s.record.is_set() else 'Recording' if ok else 'Waiting for tracking'
            self.phase.config(text=f'{state}    /    {self.rate:.1f} processed fps',foreground='#ffca72' if state.startswith('Waiting') else '#67e1c6')
            self.readout.config(text=f'{count} markers     /     {lines} lines     /     {n:,} points in view     /     {s.stats["rejected"]:,} rejected frames')
            self.metrics.config(text=f'{len(s.frames):,} frames   /   {s.stats["samples"]:,} points')
            self.note.set('Return slowly to the last tracked view. Check markers, crop and depth limits.' if state.startswith('Waiting') else
                          'Drag to crop the green points. Right-click to clear. The orange markers are tracked across the whole frame.')
        if not self.events.empty():
            message,result=self.events.get()
            self.note.set(message)
            if self.current:self.refresh()
            self.current=None
            self.busy=False
            self.result=result
            self.phase.config(text='USB   /   INSPIRE 2',foreground='#67e1c6')
            self.state()
            if self.closing:self.root.destroy();return
        self.root.after(32,self.poll)

    def mesh(self):
        p=self.scans[self.files.current()]
        options=float(self.pitch.get()),int(self.support.get()),self.largest.get(),self.smooth.get(),self.cut.get()
        self.busy=True
        self.state()
        self.note.set('Building surface from registered laser frames…')
        def worker():
            try:
                dest,r=build(p,*options)
                self.events.put((f"Saved {dest.name}   /   {r['triangles']:,} triangles at {r['spacing_mm']:.2f} mm",dest))
            except Exception as exc:self.events.put((str(exc),None))
        threading.Thread(target=worker).start()

    def points(self):
        self.show(self.scans[self.files.current()].with_suffix('.ply'))

    def show(self,path):
        subprocess.Popen([sys.executable,'-B',str(HERE/'app.pyw'),'--view',str(path)])

    def folder(self):
        DIRECT.mkdir(exist_ok=True,parents=True)
        os.startfile(DIRECT)

    def close(self):
        if self.busy:
            self.closing=True
            self.stop()
        else:self.root.destroy()


if __name__=='__main__':
    priority()
    root=tk.Tk()
    app=LaserApp(root)
    root.mainloop()
