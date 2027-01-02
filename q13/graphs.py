"""Build self-contained plots from the public synthetic windows only."""
from .arena import HERE,np,json
def series():
    import gzip
    extra=HERE/'balance/repeat01/windows.gz'
    new=json.load(gzip.open(extra)) if extra.exists() else {}
    data={}
    for dyn in ['new','stock']:
        for sign in ['-0.24','0.24']:
            tag=dyn+'_'+sign
            first=HERE/'balance/fork01'
            h=np.load(first/(tag+'-window.npz'))
            z=np.load(first/(dyn+'_0.0-window.npz'))
            s=np.load(HERE/'balance/support01'/(tag+'.npz'))
            data[tag]={}
            for n in ['q12','joint','onnx']+(['student'] if new else []):
                if n=='student':
                    a=np.asarray(new[tag]['trace']);f=np.asarray(new[tag]['feet'])
                    neutral=np.asarray(new[dyn+'_0.0']['trace'])
                else:a=h[n];f=s[n];neutral=z[n]
                assert np.array_equal(f[:,0],a[:,0]) and np.array_equal(a[:,0],np.arange(55,146))
                u=f[:,1:7]-f[5,1:7]
                x=np.stack([a[:,1],a[:,2],a[:,9],a[:,10],u[:,0]*1000,u[:,3]*1000,
                    1000*(a[:,6]-neutral[:,6]),a[:,17],a[:,59],a[:,14],a[:,15],a[:,16]],1)
                data[tag][n]=np.round(x,4).tolist()
    return data
def write():
    src=(HERE/'graphs.html.in').read_text(encoding='utf8')
    dst=HERE/'DYNAMICS.html'
    dst.write_bytes(src.replace('/*DATA*/',json.dumps(series(),separators=(',',':'))).encode())
if __name__=='__main__':write()
