import json, glob
import matplotlib
matplotlib.use("pdf")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
for f in glob.glob("/usr/share/fonts/opentype/inter/Inter-*.otf"):
    fm.fontManager.addfont(f)
RED="#E4002B"; INK="#14181F"; MUTED="#545E6E"; GRID="#E3E7ED"; A="#2A78D6"; B="#EB6834"
SEQ=["#9AA4B4","#6E7889","#E4002B","#9E001E","#14181F"]
plt.rcParams.update({"font.family":"Inter","font.size":8.5,"axes.edgecolor":"#B8C0CC","axes.labelcolor":INK,
  "xtick.color":MUTED,"ytick.color":MUTED,"axes.grid":True,"grid.color":GRID,"grid.linewidth":0.6,
  "axes.spines.top":False,"axes.spines.right":False,"legend.frameon":False,"lines.linewidth":1.6,
  "axes.titlesize":9,"axes.titleweight":"semibold","axes.titlelocation":"left","pdf.fonttype":42})
d=json.load(open("dados.json"))
def save(fig,name): fig.tight_layout(); fig.savefig(name); plt.close(fig)
W=(6.3,2.7)

# 1 pneu Fy x alpha
fig,ax=plt.subplots(figsize=W)
for c,col in zip(d["tire_curves"],SEQ):
    xs=[p[0] for p in c["pts"] if p[0]>=0]; ys=[p[1] for p in c["pts"] if p[0]>=0]
    ax.plot(xs,ys,color=col,label=f"Fz = {c['fz']:.0f} N")
ax.set_xlabel("ângulo de deriva α [°]"); ax.set_ylabel("força lateral Fy [N]"); ax.legend(ncol=5,loc="lower right",fontsize=7.5)
ax.set_xlim(0,20); ax.set_ylim(0,None); save(fig,"fig_pneu_fy.pdf")

# 2 sensibilidade a carga
fig,(a1,a2)=plt.subplots(1,2,figsize=W)
L=d["load"]; fz=[r[0] for r in L]
a1.plot(fz,[r[1]/1000*3.14159/180*1000/1000 for r in L],color=RED)  # placeholder overwritten below
a1.cla()
a1.plot(fz,[r[1]*0.0174533 for r in L],color=RED); a1.set_xlabel("carga Fz [N]"); a1.set_ylabel("Cα [N/°]"); a1.set_title("Rigidez de curvatura satura")
a2.plot(fz,[r[2] for r in L],color=RED,label="μ(Fz)·Fz (modelo)"); a2.plot(fz,[1.55*x for x in fz],color=MUTED,ls="--",label="μ constante")
a2.set_xlabel("carga Fz [N]"); a2.set_ylabel("Fy máximo [N]"); a2.set_title("Atrito cai com a carga"); a2.legend(fontsize=7.5)
save(fig,"fig_pneu_carga.pdf")

# 3 ackermann
fig,ax=plt.subplots(figsize=W)
for a,col in zip(d["ackermann"],["#9AA4B4","#6E7889",RED,INK]):
    sw=[p[0] for p in a["pts"]]; ax.plot(sw,[p[1] for p in a["pts"]],color=col,label=f"{a['pct']:.0f}% (interna)")
    ax.plot(sw,[p[2] for p in a["pts"]],color=col,ls="--")
ax.set_xlabel("volante [°]"); ax.set_ylabel("ângulo da roda [°]"); ax.legend(fontsize=7.5,title="Ackermann — contínua: roda interna; tracejada: externa",title_fontsize=7.5,loc="lower right")
save(fig,"fig_ackermann.pdf")

b=d["base"]; v=d["var_tlltd60"]
# 4 dirigibilidade + torque
fig,(a1,a2)=plt.subplots(1,2,figsize=W)
for r,col,lab,ls in [(b,A,"A: TLLTD 52%","-"),(v,B,"B: TLLTD 60%","-")]:
    pts=r["ramp"]["points"]
    a1.plot([p["ay_g"] for p in pts],[p["steering_wheel_deg"] for p in pts],color=col,label=lab)
    a2.plot([p["ay_g"] for p in pts],[p["steering_torque_nm"] for p in pts],color=col,label=lab)
a1.set_xlabel("aceleração lateral [g]"); a1.set_ylabel("volante [°]"); a1.set_title("Curva de dirigibilidade (40 km/h)"); a1.legend(fontsize=7.5)
a2.set_xlabel("aceleração lateral [g]"); a2.set_ylabel("torque no volante [N·m]"); a2.set_title("Torque no volante (40 km/h)")
save(fig,"fig_rampa.pdf")

# 5 varredura + degrau
fig,(a1,a2)=plt.subplots(1,2,figsize=W)
s=b["sweep"]; a1.plot([p[0] for p in s["out"]],[p[1] for p in s["out"]],color=RED,label="ida (girando para fora)")
a1.plot([p[0] for p in s["back"]],[p[1] for p in s["back"]],color=INK,ls="--",label="volta")
a1.set_xlabel("volante [°]"); a1.set_ylabel("torque [N·m]"); a1.set_title("Varredura a 10 km/h"); a1.legend(fontsize=7.5)
for st,col in zip(b["steps"],["#9AA4B4",RED,INK]):
    a2.plot([p[0] for p in st["trace"]],[p[1] for p in st["trace"]],color=col,label=f"{st['speed_kmh']:.0f} km/h")
a2.axhline(1,color=MUTED,lw=0.8,ls=":"); a2.set_xlabel("tempo desde o comando [s]"); a2.set_ylabel("r / r regime"); a2.set_title("Degrau de esterço (0,4 g)"); a2.legend(fontsize=7.5)
save(fig,"fig_varredura_degrau.pdf")

# 6 aero
fig,(a1,a2)=plt.subplots(1,2,figsize=W)
for a,col,lab in [(d["aero"][0],MUTED,"sem asa"),(d["aero"][1],RED,"com asa (CL·A 3,0; CP 46%)")]:
    a1.plot([p[0] for p in a["pts"]],[p[1] for p in a["pts"]],color=col,marker="o",ms=3,label=lab)
    a2.plot([p[0] for p in a["pts"]],[p[2] for p in a["pts"]],color=col,marker="o",ms=3,label=lab)
a1.set_xlabel("velocidade [km/h]"); a1.set_ylabel("ay máximo [g]"); a1.set_title("Limite lateral"); a1.legend(fontsize=7.5)
a2.set_xlabel("velocidade [km/h]"); a2.set_ylabel("K [°/g]"); a2.set_title("Gradiente de subesterço")
save(fig,"fig_aero.pdf")
print(json.dumps({k:[(p[0],round(p[1],3),round(p[2],3)) for p in d["aero"][i]["pts"]] for i,k in enumerate(["sem","com"])}))
for r,n in [(b,"base"),(v,"tlltd60")]:
    R=r["ramp"]; print(n, round(R["understeer_gradient_deg_g"],3), round(R["torque_gradient_nm_g"],2), round(R["ay_max_g"],3), round(R["torque_peak_nm"],2), round(R["skidpad_time_est_s"],3), round(r["sweep"]["torque_at_lock_nm"],2), round(r["ramp_high"]["ay_max_g"],3), [round(s["response_time_s"]*1000) for s in r["steps"]])
