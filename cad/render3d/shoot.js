const {chromium}=require('playwright');const http=require('http');const fs=require('fs');const path=require('path');
const root='/tmp/r3d';const out=process.argv[2];
const srv=http.createServer((q,s)=>{const f=path.join(root,decodeURIComponent(q.url.split('?')[0]));fs.readFile(f,(e,d)=>{if(e){s.writeHead(404);return s.end()}
 s.writeHead(200,{'Content-Type':f.endsWith('.js')?'text/javascript':f.endsWith('.html')?'text/html':f.endsWith('.json')?'application/json':'application/octet-stream'});s.end(d)})}).listen(8765);
(async()=>{const b=await chromium.launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist']});
 const p=await b.newPage({viewport:{width:2400,height:1400}});p.on('console',m=>console.log('page:',m.text()));p.on('pageerror',e=>console.log('ERR',e.message));
 await p.goto('http://127.0.0.1:8765/index.html');await p.waitForFunction('window.ready===true',null,{timeout:600000});
 const views=JSON.parse(fs.readFileSync(root+'/views.json'));
 for(const v of views){await p.evaluate(v=>window.view(v),v);await p.screenshot({path:`${out}/${v.file}.png`});console.log(v.file)}
 await b.close();srv.close()})();
