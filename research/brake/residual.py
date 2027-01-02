"""Aggregate withheld motion errors only, no private samples or controller fitting."""
from .predict import *
def launch():
    tag='residual01'
    d=OUT/tag;d.mkdir(exist_ok=False)
    F.init()
    out={}
    for label in ['prefix01','trend01','context01']:
        a=json.loads((OUT/label/'lock.json').read_bytes())[0]
        for i in ([1]if label=='context01'else [0,1]):
            m=[91,59][i];y,_=F.run(i,a,last=m)
            ref=F.r.real[F.r.T:F.r.T+m]
            z=y[-m:]
            q=np.degrees(z[:,:14]-ref[:,:14])
            err=pitch(z)-pitch(ref)
            v=z[:,18]-ref[:,18]
            record=[]
            for b,e in ([(20,40),(40,60),(60,68),(68,77),(77,85),(85,91)] if i==0 else [(20,32),(32,40),(40,46),(46,50),(50,55),(55,59)]):
                s=slice(b,e)
                def area(x):
                    return np.degrees(np.trapezoid(x[s,18],dx=.02)) if hasattr(np,'trapezoid')else np.degrees(np.trapz(x[s,18],dx=.02))
                def closure(x):
                    return (pitch(x)[e-1]-pitch(x)[b])-area(x)
                values=dict(pitch_rmse=rms(err[s]),pitch_bias=err[s].mean(),speed_bias=v[s].mean(),
                        gyro_excess=area(z)-area(ref),real_closure=closure(ref),sim_closure=closure(z),
                        hip=rms(q[s][:,[2,11]]),knee=rms(q[s][:,[3,12]]),ankle=rms(q[s][:,[4,13]]),
                        head=rms(q[s][:,5:9]))
                record.append([b,e,{k:round(float(x),4) for k,x in values.items()}])
            out[label+str(i)]=record
    (d/'summary.json').write_text(json.dumps(out,indent=1))
    (d/'end.json').write_text(json.dumps(dict(driver=fingerprint(__file__),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())))
if __name__=='__main__':launch()
