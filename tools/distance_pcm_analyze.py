"""Lossless real-room distance capture replay through current firmware C DSP.

Candidates vary energy evidence, not coordinate mapping or the known speaker
sector. Quiet errors and correct-sector coverage must both be reported.
"""
import argparse
import ctypes
import json
import math
from pathlib import Path
import re
import wave
import numpy as np
from replay_doa_pipeline import build, FIELDS


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('wav',type=Path)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--checked-prefix',action='store_true',help='Use only complete clips before a terminal USB disconnect')
    ap.add_argument('--variants',nargs='+',choices=['current','energy120','energy110','broad120','broad110'],
                    default=['current','energy120','energy110'])
    args=ap.parse_args()
    meta=json.loads(args.wav.with_suffix('.json').read_text())
    if (meta.get('interrupted') and not args.checked_prefix) or any(meta[k] for k in ['crc_errors','sequence_gaps','dma_overflows']):
        raise ValueError('Capture interrupted or not lossless')
    if meta.get('interrupted'):
        meta['clips']=[c for c in meta['clips'] if 'actual_start' in c and
                       c['actual_start']+c['duration']<=meta['recorded_seconds']]
        print('Using checked prefix only:',meta['recorded_seconds'],'seconds;',len(meta['clips']),'complete clips',flush=True)
    with wave.open(str(args.wav)) as w:
        assert w.getnchannels()==4 and w.getframerate()==48000
        pcm=np.frombuffer(w.readframes(w.getnframes()),'<i2').reshape(-1,4)
    report={}
    for name in args.variants:
        ratio=None if name=='current' else (1.20 if name.endswith('120') else 1.10)
        def transform(main,gcc):
            if ratio is not None:
                main,count=re.subn(r'(#define DOA_TRACK_MIN_ENERGY_RATIO\s+)\([\d.]+f\)',r'\g<1>('+str(ratio)+'f)',main)
                if count!=1:raise ValueError('Tracking energy ratio definition not found')
                # Test only evidence already spatially qualified; the strong
                # activation thresholds and opposite guards remain unchanged.
                # Keep the event helper's current ratio fixed; vary only the
                # main ordinary tracking energy gate in these candidates.
            if name.startswith('broad'):
                needle='            doa_result.zero_delay_score, doa_result.confidence, doa_result.mirror_ratio);'
                assert main.count(needle)==1
                main=main.replace(needle,needle+f'''
        weak_evidence |= srp_valid && brms >= fmaxf(.0003f,s_rms_floor*{ratio}f) &&
            doa_result.score >= .010f && doa_result.confidence >= .25f &&
            doa_result.mirror_ratio < .85f &&
            doa_result.score > doa_result.zero_delay_score + fmaxf(.001f,doa_result.score*.06f);
''')
            return main,gcc
        lib=build('distance-'+name,transform)
        lib.replay_pipeline_reset()
        output=[];power_frames=[];applied=False
        for start in range(0,len(pcm)-1023,1024):
            block=np.ascontiguousarray(pcm[start:start+1024])
            values=(ctypes.c_float*len(FIELDS))()
            lib.replay_pipeline_frame(block.ctypes.data_as(ctypes.POINTER(ctypes.c_int16)),values)
            t=start/48000
            output.append([t,*values])
            if 1<=t<4:
                power=(ctypes.c_float*(4*513))();lib.replay_power(power)
                power_frames.append(np.array(power))
            if t>=4 and not applied:
                profile=np.ascontiguousarray(np.mean(power_frames,axis=0),dtype=np.float32)
                lib.replay_apply_profile(profile.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))
                applied=True
        rows=np.array(output)
        def summarize(mask):
            data=rows[mask];valid=data[data[:,10]>.5]
            raw=data[:,2]
            in_sector=lambda a:((a>=180)&(a<=270))
            mean=float(np.degrees(np.arctan2(np.sin(np.deg2rad(valid[:,1])).sum(),np.cos(np.deg2rad(valid[:,1])).sum()))%360) if len(valid) else None
            return dict(frames=len(data),updated=len(valid),
                updated_fraction=round(len(valid)/max(1,len(data)),3),
                updated_in_sector=round(float(in_sector(valid[:,1]).sum())/max(1,len(valid)),3),
                raw_in_sector=round(float(in_sector(raw).mean()),3) if len(raw) else None,
                mean=round(mean,1) if mean is not None else None,
                band_rms=round(float(np.median(data[:,6])),7) if len(data) else None,
                floor=round(float(np.median(data[:,7])),7) if len(data) else None)
        quiet=(rows[:,0]>=4)&(rows[:,0]<4.8)
        results=[]
        for clip in meta['clips']:
            start=clip['actual_start'];end=start+clip['duration']
            results.append(dict(name=clip['name'],**summarize((rows[:,0]>=start+.35)&(rows[:,0]<end-.1))))
            quiet|=(rows[:,0]>=end+1.1)&(rows[:,0]<end+1.45)
        report[name]=dict(quiet=summarize(quiet),results=results)
        print(name,json.dumps(report[name]),flush=True)
        args.out.write_text(json.dumps(report,indent=2),encoding='utf-8')
        np.save(args.out.with_name(args.out.stem+'-'+name+'.npy'),rows)


if __name__=='__main__':main()
