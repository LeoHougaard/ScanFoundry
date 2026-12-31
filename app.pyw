# SPDX-License-Identifier: AGPL-3.0-or-later
import os
import sys
import queue
import subprocess
import threading
import tkinter as tk
from tkinter import ttk
from pathlib import Path
from datetime import datetime
from fusion import reconstruct, save, projects, priority, OUTPUT


def view(path):
    # Use the same six-axis viewer for saved scans and the legacy workbench.
    studio=Path(__file__).with_name('InspireFusion.exe')
    if studio.is_file():
        with path.open('rb') as f:
            header=f.read(512).split(b'end_header')[0]
        if (header.startswith(b'ply\nformat binary_little_endian 1.0\ncomment INSPIRE 2 ') or
            (b'comment VTK generated PLY File' in header and b'property list uchar int vertex_indices' in header
             and header.count(b'property ')==(7 if b'property float nx' in header else 4))):
            subprocess.Popen([studio,'view',path])
            return
    import vtkmodules.vtkInteractionStyle
    import vtkmodules.vtkRenderingOpenGL2
    from vtkmodules.vtkIOPLY import vtkPLYReader
    from vtkmodules.vtkRenderingCore import (vtkRenderer, vtkRenderWindow, vtkRenderWindowInteractor,
                                             vtkActor, vtkPolyDataMapper)
    from vtkmodules.vtkInteractionStyle import vtkInteractorStyleTrackballCamera
    read = vtkPLYReader()
    read.SetFileName(str(path))
    mapper = vtkPolyDataMapper()
    read.Update()
    points=read.GetOutput().GetNumberOfPolys()==0
    if points:
        from vtkmodules.vtkFiltersGeneral import vtkVertexGlyphFilter
        glyph=vtkVertexGlyphFilter()
        glyph.SetInputConnection(read.GetOutputPort())
        mapper.SetInputConnection(glyph.GetOutputPort())
    else:
        mapper.SetInputConnection(read.GetOutputPort())
    actor = vtkActor()
    actor.SetMapper(mapper)
    if points:
        actor.GetProperty().SetPointSize(2)
        actor.GetProperty().LightingOff()
    actor.GetProperty().SetColor(.55, .84, .85)
    actor.GetProperty().SetSpecular(.18)
    actor.GetProperty().SetSpecularPower(20)
    scene = vtkRenderer()
    scene.AddActor(actor)
    scene.SetBackground(.055,.085,.115)
    scene.GetActiveCamera().SetViewUp(0,-1,0)
    scene.GetActiveCamera().SetPosition(0,0,-1)
    scene.GetActiveCamera().ParallelProjectionOn()
    scene.ResetCamera()
    win = vtkRenderWindow()
    win.AddRenderer(scene)
    win.SetSize(930,720)
    win.SetWindowName("Inspire Fusion   /   "+path.stem+"   /   Drag to orbit, wheel to zoom, R to reset")
    controls = vtkRenderWindowInteractor()
    controls.SetRenderWindow(win)
    controls.SetInteractorStyle(vtkInteractorStyleTrackballCamera())
    win.Render()
    controls.Start()


class App:
    def __init__(self, root):
        self.root = root
        root.title("Inspire Fusion")
        root.configure(bg='#10232c')
        root.geometry('880x635')
        root.minsize(800,615)
        root.option_add('*Font', '{Segoe UI} 10')
        style = ttk.Style()
        style.theme_use("clam")
        style.configure('.',font=('Segoe UI',10),background='#10232c',foreground='#edf6f5')
        style.configure('TButton',background='#244550',borderwidth=0,padding=(12,8))
        style.map('TButton',background=[('active','#306170')], foreground=[('disabled','#82979e')])
        style.configure('Run.TButton',background='#67e1c6',foreground='#0b302f',font=('Segoe UI Semibold',11))
        style.map('Run.TButton',background=[('active','#a1f4de'),('disabled','#335159')])
        style.configure('TCheckbutton',indicatorbackground='#5fd5be')
        style.map('TCheckbutton',background=[('active','#10232c')])
        style.configure('TCombobox',fieldbackground='#edf6f5',foreground='#10232c',padding=5)
        style.map('TCombobox',fieldbackground=[('readonly','#edf6f5')],foreground=[('readonly','#10232c')])
        pad = ttk.Frame(root,padding=(24,18))
        pad.pack(fill='both',expand=True)
        title = ttk.Frame(pad)
        title.pack(fill='x')
        ttk.Label(title,text="Inspire Fusion",font=('Segoe UI Semibold',21)).pack(side='left')
        ttk.Label(title,text='INSPIRE 2    /    OpenCL',foreground='#67e1c6').pack(side='right')
        ttk.Button(title,text='Laser scanner',command=lambda:subprocess.Popen(
            [str(Path(__file__).with_name('InspireFusion.exe'))])).pack(side='right',padx=16)
        self.status = tk.StringVar(value="Choose a saved scan. Finish saving in Revo Scan before building.")
        ttk.Label(pad,textvariable=self.status,wraplength=730,foreground='#b9d5dc').pack(side='bottom',anchor='w',pady=(12,0))
        main = ttk.Frame(pad)
        main.pack(expand=True,fill='both',pady=(12,0))
        left = ttk.Frame(main)
        left.pack(side='left',fill='both',expand=True)
        head = ttk.Frame(left)
        head.pack(fill='x',pady=(0,8))
        ttk.Label(head,text="Saved scans",font=('Segoe UI Semibold',12)).pack(side='left')
        ttk.Button(head,text='Refresh',command=self.refresh).pack(side='right')
        bar = ttk.Scrollbar(left)
        bar.pack(side='right',fill='y')
        self.list = tk.Listbox(left,bg='#162f3a',fg='#deefef',selectbackground='#296959',
                               selectforeground='white',font=('Consolas',11),highlightthickness=0,
                               activestyle='none',borderwidth=0,exportselection=False,yscrollcommand=bar.set)
        bar.config(command=self.list.yview)
        self.list.pack(fill='both',expand=True)
        self.list.bind('<<ListboxSelect>>',self.select)
        right = ttk.Frame(main,width=360)
        right.pack(side='right',fill='y',padx=(20,0))
        right.pack_propagate(False)
        self.thumb = tk.Canvas(right,bg='#0a1b23',height=155,highlightthickness=0)
        self.thumb.pack(fill='x')
        self.pitch = tk.StringVar(value="0.18")
        self.support = tk.StringVar(value="5")
        for label,var,vals in [('Spacing (mm)',self.pitch,['0.12','0.15','0.18','0.20','0.25','0.35','0.50']),
                               ('Minimum support',self.support,['1','2','3','5','8','10'])]:
            row = ttk.Frame(right)
            row.pack(fill='x',pady=(10,0))
            ttk.Label(row,text=label).pack(side='left')
            ttk.Combobox(row,values=vals,textvariable=var,width=8,state='readonly').pack(side='right')
        self.largest = tk.BooleanVar(value=True)
        ttk.Checkbutton(right,text='Keep largest connected surface only',variable=self.largest).pack(anchor='w',pady=10)
        self.smooth = tk.BooleanVar(value=False)
        ttk.Checkbutton(right,text='Smooth surface after fusion',variable=self.smooth).pack(anchor='w',pady=(0,10))
        self.go = ttk.Button(right,text='Build and save PLY',command=self.build,style='Run.TButton')
        self.go.pack(fill='x')
        buttons = ttk.Frame(right)
        buttons.pack(fill='x',pady=(10,0))
        self.open = ttk.Button(buttons,text='View last result',command=self.show,state='disabled')
        self.open.pack(side='left')
        ttk.Button(buttons,text='Open exports',command=self.exports).pack(side='right')
        self.events = queue.Queue()
        self.refresh()
        root.after(100,self.poll)

    def refresh(self):
        self.items = projects()
        self.list.delete(0,'end')
        for p,mode in self.items:
            try:
                stamp = datetime.strptime(p.stem,'%Y%m%d%H%M%S').strftime('%d %b %Y   %H:%M:%S')
            except ValueError:
                stamp = p.stem
            self.list.insert('end', f'  {stamp}   {mode}')
        if self.items:
            self.list.selection_set(0)
            self.select()
        else:
            self.status.set('No saved Revo Scan 6 frame projects found.')
        if OUTPUT.exists():
            last = max(OUTPUT.glob('*.ply'),key=lambda f:f.stat().st_mtime,default=None)
            if last:
                self.result=last
                self.open.config(state='normal')

    def select(self, event=None):
        if not self.list.curselection():
            return
        path,mode = self.items[self.list.curselection()[0]]
        self.thumb.delete('all')
        try:
            img = tk.PhotoImage(file=str(path.parent/'preview.png'))
            self.pic = img.subsample(max(1,(img.width()+359)//360,(img.height()+154)//155))
            self.thumb.create_image(180,77,image=self.pic)
        except tk.TclError:
            self.thumb.create_text(180,77,text='No preview saved',fill='#c7e0df')
        if self.go.instate(['!disabled']):
            self.status.set('Experimental Full Field projection. Check scale and alignment.' if mode=='Depth'
                            else 'Laser scan. Large regions use coarser spacing to limit memory. Lower support recovers thin edges.')

    def build(self):
        if not self.list.curselection():
            return
        path = self.items[self.list.curselection()[0]][0]
        opts = float(self.pitch.get()),float(self.support.get()),self.largest.get()
        smooth = self.smooth.get()
        self.go.config(state='disabled')
        self.status.set('Reading saved frames…')
        def worker():
            try:
                mesh,r = reconstruct(path,*opts,log=lambda s:self.events.put(('progress',s)),smooth=smooth)
                dest = save(mesh,r)
                self.events.put(('done',(dest,r)))
            except Exception as e:
                self.events.put(('error',str(e)))
        threading.Thread(target=worker).start()

    def poll(self):
        while not self.events.empty():
            kind,data = self.events.get()
            if kind!='progress':
                self.go.config(state='normal')
            if kind=='done':
                self.result,r = data
                self.open.config(state='normal')
                self.status.set(f"Saved {r['project']}   /   {r['spacing_mm']:.2f} mm   /   {r['triangles']:,} triangles   /   {r['elapsed_s']:.2f} s")
            else:
                self.status.set(data)
        self.root.after(100,self.poll)

    def show(self):
        subprocess.Popen([sys.executable,'-B',__file__,'--view',str(self.result)])

    def exports(self):
        OUTPUT.mkdir(exist_ok=True,parents=True)
        os.startfile(OUTPUT)


if __name__=='__main__':
    priority()
    if len(sys.argv)==3 and sys.argv[1]=='--view':
        view(Path(sys.argv[2]))
    else:
        root=tk.Tk()
        app=App(root)
        root.mainloop()
