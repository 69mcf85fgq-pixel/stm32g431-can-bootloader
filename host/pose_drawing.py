"""Perspective projection of a small sensor PCB, with rotating body axes."""
import math
from pose import matrix
from imu_view import paint, title

COLORS = ('#007c71','#2860c1','#bd5c1c')


def board(ctx, q, cx, cy, scale):
    # Right-handed camera basis. A point nearer the eye projects larger.
    mat = matrix(q)
    def world(x,y,z):
        h = (.8*x+.6*y)
        v = (-.6*x+.8*y)
        depth = -.80*v+.60*z
        k = scale*9/(9-depth)
        return cx+k*h, cy-k*(.60*v+.80*z)

    def project(x,y,z):
        return world(*(u*x+v*y+w*z for u,v,w in mat))

    def line(p1,p2,c,lw=1):
        ctx.move_to(*p1)
        ctx.line_to(*p2)
        paint(ctx,c)
        ctx.set_line_width(lw)
        ctx.stroke()

    def poly(points,c,border=None):
        ctx.move_to(*project(*points[0]))
        for pt in points[1:]:
            ctx.line_to(*project(*pt))
        ctx.close_path()
        paint(ctx,c)
        if border:
            ctx.fill_preserve()
            paint(ctx,border)
            ctx.set_line_width(1)
            ctx.stroke()
        else:
            ctx.fill()

    def pad(x,y,z,r,c):
        poly([(x+r*math.cos(i*math.tau/24),y+r*math.sin(i*math.tau/24),z)
              for i in range(24)],c)

    def rect(x,y,w,h,z,c):
        poly([(x,y,z),(x+w,y,z),(x+w,y+h,z),(x,y+h,z)],c)

    # Reference plane stays still as the board turns.
    for i in range(-6,7):
        u=i*.34
        for a,b in [((u,-2),(u,2)),((-2,u),(2,u))]:
            line(world(*a,0),world(*b,0),'#e2eaf1')
    center=world(0,0,0)
    line(center,world(0,0,1.65),'#91a5b8',1.5)
    corners=[(-1.42,-.83),(1.42,-.83),(1.50,-.75),(1.50,.75),
             (1.42,.83),(-1.42,.83),(-1.5,.75),(-1.5,-.75)]
    # Face visibility from the actual viewpoint, expressed in the PCB frame.
    eye=[sum(mat[j][i]*v for j,v in enumerate((4.32,-5.76,5.4))) for i in range(3)]
    for a,b in zip(corners,corners[1:]+corners[:1]):
        if (b[1]-a[1])*(eye[0]-a[0])-(b[0]-a[0])*(eye[1]-a[1])>0:
            poly([(*a,-.065),(*b,-.065),(*b,.065),(*a,.065)],'#0c3458','#153957')
    if abs(eye[2])>.065:
        front=eye[2]>0
        z=.065 if front else -.065
        poly([(*p,z) for p in corners],'#115fa0' if front else '#104775','#113f6a')
        for i in range(8):
            x=-1.19+.34*i
            pad(x,.61,z,.105,'#f9cf76')
            pad(x,.61,z,.053,'#142b40')
            line(project(x,.485,z),project(x*.46,.19,z),'#367eac',1.8)
        for x in (-1.18,1.18):
            pad(x,-.52,z,.174,'#d9b267')
            pad(x,-.52,z,.122,'#eef5fa')
        if front:
            for i in range(6):
                for side in (-1,1):
                    rect(-.29+.105*i,side*.345-.035,.05,.07,z,'#ddd9c5')
                    rect(side*.345-.035,-.29+.105*i,.07,.05,z,'#ddd9c5')
            rect(-.32,-.32,.64,.64,z,'#182839')
            pad(-.21,.21,z,.035,'#bad8ea')
            rect(-.32,-.67,.64,.21,z,'#ead8ae')
            rect(-.24,-.67,.48,.21,z,'#e5a43b')
            for x in [-.92,.62]:
                for y in (-.26,.03,.26):
                    rect(x,y,.31,.115,z,'#cbe0ed')
                    rect(x+.06,y,.19,.115,z,'#243951')
        else:
            for i in range(5):
                rect(-.62,-.38+i*.13,1.24,.035,z,'#4081ab')
    for axis,(v,c) in enumerate(zip(((1.92,0,0),(0,1.5,0),(0,0,1.5)),COLORS)):
        x,y=project(*v)
        line(center,(x,y),c,2.5)
        ctx.arc(x,y,11,0,math.tau)
        paint(ctx,c);ctx.fill()
        title(ctx,x-4.5,y-9,'XYZ'[axis],12,'#ffffff',True)


def chart(ctx,w,h,points,span):
    left,right=62,w-42
    base=h-95
    start=max(0., points[-1][0]-span) if points else 0.
    for a in (-90,0,90):
        y=base-a*.49
        paint(ctx,'#dbe6ef')
        ctx.move_to(left,y);ctx.line_to(right,y);ctx.stroke()
        title(ctx,15,y-10,str(a)+'°',12)
    for i in range(0,int(span)+1,5):
        x=left+(right-left)*i/span
        title(ctx,x-10,base+49,str(i if start==0 else i-int(span))+' s',12)
    ctx.save()
    ctx.rectangle(left,base-48,right-left,96)
    ctx.clip()
    for axis,c in enumerate(COLORS[:2]):
        paint(ctx,c);ctx.set_line_width(2)
        last=None
        for t,angles in points:
            if t<start: continue
            xy=left+(right-left)*(t-start)/span, base-angles[axis]*.49
            if last is None or abs(angles[axis]-last)>180:
                ctx.move_to(*xy)
            else:
                ctx.line_to(*xy)
            last=angles[axis]
        ctx.stroke()
    ctx.restore()
