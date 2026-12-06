"""Resumen de un registros/marcha_*.npz: periodo, IMU, acciones, rango, error de seguimiento y recortes.

Uso (en la carpeta a_bordo):  python analizar_registro.py registros/marcha_XXXX.npz
"""
import sys, numpy as np
sys.path.insert(0, ".")
from politica import Politica, Articulaciones
d = np.load(sys.argv[1])["datos"]
# t,cmd3,obs47,accion12,pasos_obj12,pasos_med12,qd12,volt
t=d[:,0]; cmd=d[:,1:4]; obs=d[:,4:51]; acc=d[:,51:63]; pobj=d[:,63:75]; pmed=d[:,75:87]
pol=Politica("../../politica/policy.onnx"); art=Articulaciones("../mapa_articulaciones.json", pol.nombres)
dt=np.diff(t)
print(f"{len(d)} ciclos, {t[-1]-t[0]:.1f} s, periodo medio {dt.mean()*1000:.1f} ms (max {dt.max()*1000:.1f})")
print(f"gyro max |w| {np.abs(obs[:,0:3]).max():.2f} rad/s   grav z min {obs[:,5].max():.3f}  cmd {cmd[0]}")
qobj=art.a_rad(pobj); qmed=art.a_rad(pmed)
recorte=(pobj<=art.tope_min)|(pobj>=art.tope_max)
print(f"{'articulacion':<24} {'acc media':>9} {'acc max':>8} {'q min':>7} {'q max':>7} {'err rms':>8} {'recortes':>8}")
for j,n in enumerate(art.nombres):
    e=np.degrees(np.sqrt(np.mean((qobj[1:,j]-qmed[1:,j])**2)))
    print(f"{n:<24} {np.abs(acc[:,j]).mean():9.2f} {np.abs(acc[:,j]).max():8.2f} {qmed[:,j].min():+7.3f} {qmed[:,j].max():+7.3f} {e:6.1f}°  {recorte[:,j].mean()*100:6.1f}%")
