import json
import pathlib
import re
import subprocess

ROOT = pathlib.Path(__file__).resolve().parents[1]


def test_calibration_buttons_progress_and_network_failure():
    html = (ROOT/'main/wifi/web_page.html').read_text(encoding='utf-8')
    script = re.search(r'<script>(.*)</script>', html, re.S).group(1)
    # Run the complete dashboard script against a minimal DOM. Validate the
    # user flow, including busy/error paths, without requiring a physical board.
    harness = r'''
const vm=require('vm');
const elements={};
const ctx=new Proxy({}, {get:(t,p)=>t[p]||(()=>{}),set:(t,p,v)=>(t[p]=v,true)});
const document={getElementById:(id)=>elements[id]||(elements[id]={style:{},width:240,height:240,getContext:()=>ctx})};
const sandbox={document, EventSource:function(){}, setTimeout:()=>{}, fetch:()=>new Promise(()=>{})};
vm.createContext(sandbox);vm.runInContext(SCRIPT,sandbox);
function check(x,message){if(!x)throw Error(message);}
function status(state,extra={}){sandbox.showCalibration({available:true,storage:true,saved:true,state,progress:42,...extra});}
status('idle');check(!elements.calStart.disabled&&elements.calCancel.disabled,'ready actions');
status('preparing');check(elements.calStart.disabled&&!elements.calCancel.disabled,'preparing actions');
status('measuring');check(elements.calProgress.value===42,'progress');
status('saving');check(elements.calStart.disabled&&elements.calCancel.disabled,'saving actions');
status('done');check(!elements.calStart.disabled&&elements.calStatus.textContent.includes('完成'),'done/retry');
status('failed',{error:'save_failed'});check(elements.calStatus.textContent.includes('保留'),'preserve old result');
status('idle',{available:false});check(elements.calStart.disabled,'unsupported mode');
(async()=>{
    sandbox.fetch=async()=>({ok:true,json:async()=>({available:true,storage:true,state:'preparing',progress:0})});
    await sandbox.calibrationCommand('start');check(elements.calStart.disabled&&!elements.calCancel.disabled,'start request');
    sandbox.fetch=async()=>{throw Error('offline');};
    await sandbox.pollCalibration();check(elements.calStart.disabled&&elements.calCancel.disabled,'offline actions');
    console.log('PASS web calibration controls');
})().catch(e=>{console.error(e);process.exitCode=1;});
'''.replace('SCRIPT', json.dumps(script))
    subprocess.run(['node'], input=harness, text=True, encoding='utf-8', check=True)
