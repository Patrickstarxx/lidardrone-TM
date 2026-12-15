// Read only the top-level X11 pixmap that belongs to this gzclient.
#include <QImage>
#include <X11/Xlib.h>
#include <X11/Xatom.h>
#include <X11/Xutil.h>
#include <X11/extensions/Xcomposite.h>
#include <cstdlib>
#include <iostream>

int main(int argc, char **argv) {
  if (argc != 4) return 2;
  Display *d = XOpenDisplay(nullptr);
  if (!d) return 3;
  Window w = std::strtoul(argv[1],nullptr,10);
  if (!w || w == DefaultRootWindow(d)) return 4;
  Atom type;
  int bits;
  unsigned long count, extra;
  unsigned char *value = nullptr;
  if (XGetWindowProperty(d,w,XInternAtom(d,"_NET_WM_PID",True),0,1,False,
      XA_CARDINAL,&type,&bits,&count,&extra,&value) != Success ||
      !value || type!=XA_CARDINAL || bits!=32 || count!=1 ||
      *reinterpret_cast<unsigned long *>(value)!=std::strtoul(argv[2],nullptr,10)) {
    std::cerr << "X11 client PID mismatch\n";
    return 5;
  }
  XFree(value);
  XWindowAttributes attr;
  if (!XGetWindowAttributes(d,w,&attr) || attr.map_state!=IsViewable ||
      attr.width<100 || attr.height<100) return 6;
  if (XGetSelectionOwner(d,XInternAtom(d,"_NET_WM_CM_S0",False))==None) {
    std::cerr << "Compositor unavailable\n";
    return 7;
  }
  // The Qt client window may be a reparented child, not the WM's frame.
  XCompositeRedirectWindow(d,w,CompositeRedirectAutomatic);
  XSync(d,False);
  Pixmap pix = XCompositeNameWindowPixmap(d,w);
  XImage *img = XGetImage(d,pix,0,0,attr.width,attr.height,AllPlanes,ZPixmap);
  if (!img || img->bits_per_pixel!=32 || img->byte_order!=LSBFirst) return 8;
  QImage raw(reinterpret_cast<const uchar *>(img->data),img->width,img->height,
             img->bytes_per_line,QImage::Format_RGB32);
  bool ok=raw.save(QString::fromLocal8Bit(argv[3]),"PNG");
  std::cout << "XComposite window=" << w << " pid=" << argv[2]
            << " size=" << img->width << "x" << img->height << std::endl;
  XDestroyImage(img);
  XFreePixmap(d,pix);
  XCloseDisplay(d);
  return ok?0:9;
}
