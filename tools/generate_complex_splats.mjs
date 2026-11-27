#!/usr/bin/env node
// Generate real PLY scenes from the user's MIT-licensed SyntaxSplat sources.
// No browser is required. Keep source/license provenance beside generated files.
import fs from 'node:fs/promises';
import path from 'node:path';
import os from 'node:os';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import crypto from 'node:crypto';

async function scene(work, name) {
  const engine = await import(pathToFileURL(path.join(work, 'engine.js')));
  engine.state.cfg = (await import(pathToFileURL(path.join(work, 'scenes', `${name}.js`)))).default();
  engine.finalizeRest();
  return engine;
}

if (!isMainThread) {
  const engine = await scene(workerData.work, workerData.name);
  parentPort.on('message', task => {
    try {
      const result = [];
      engine.sampleChunk(engine.parts[task.part], task.count, engine.mulberry32(task.seed), result);
      const data = new Float32Array(result);
      parentPort.postMessage({ id: task.id, data }, [data.buffer]);
    } catch (error) { parentPort.postMessage({ error: error.stack ?? String(error) }); }
  });
  parentPort.postMessage({ ready: true });
} else {
  const options = {};
  for (let i = 2; i < process.argv.length; i += 2) {
    const key = process.argv[i];
    if (!['--reference','--work','--output','--scene','--workers','--size','--budget','--three','--plan'].includes(key) || !process.argv[i+1])
      throw new Error(`Unknown/incomplete option ${key}`);
    options[key.slice(2)] = process.argv[i+1];
  }
  const name = options.scene ?? 'island';
  if (!['island','reef','horror'].includes(name)) throw new Error('Scene must be island, reef, or horror');
  const work = path.resolve(options.work ?? 'out/syntax-complex-work');
  const output = path.resolve(options.output ?? 'out/complex-sources');
  const size = Number(options.size ?? 1.8);
  const budget = Number(options.budget ?? 0);
  const workers = Math.max(1, Math.min(8, Number(options.workers ?? Math.max(1,os.availableParallelism()-2))));
  if (!Number.isFinite(size) || size <= 0 || !Number.isInteger(budget) || budget < 0 || !Number.isInteger(workers))
    throw new Error('Invalid size, budget or worker count');
  await fs.mkdir(path.join(work,'scenes'),{recursive:true});
  await fs.mkdir(output,{recursive:true});
  if (options.reference) {
    const source = path.resolve(options.reference);
    for (const file of ['engine.js','export.js','LICENSE',`scenes/${name}.js`])
      await fs.copyFile(path.join(source,file),path.join(work,file));
  }
  if (options.three) await fs.copyFile(path.resolve(options.three),path.join(work,'three.js'));
  await fs.writeFile(path.join(work,'package.json'),JSON.stringify({private:true,type:'module'}));
  const three = await fs.readFile(path.join(work,'three.js'),'utf8');
  if (three.includes("export * from 'https://"))
    throw new Error('Supply the pinned local three.module.js (0.160.0) with --three; Node cannot import the browser CDN URL.');
  const engine = await scene(work,name);
  if (engine.THREE.REVISION !== '160') throw new Error('Reproduction requires three.js revision 160 (0.160.0)');
  const cfg = engine.state.cfg;
  let tasks = engine.planTasks(3000);
  const planned = tasks.reduce((n,t)=>n+t.count,0);
  const perPart = engine.parts.map(p=>({id:p.index,name:p.name,group:p.group,primitives:p.prims.length,planned:0,actual:0}));
  for (const task of tasks) perPart[task.part].planned += task.count;
  if (budget > 0 && budget < planned) {
    // Deterministic largest-remainder allocation preserves each part's share.
    const quotas = perPart.map(p=>({id:p.id,count:Math.floor(p.planned*budget/planned),fraction:p.planned*budget/planned%1}));
    let remainder = budget-quotas.reduce((n,q)=>n+q.count,0);
    for (const q of [...quotas].sort((a,b)=>b.fraction-a.fraction || a.id-b.id)) if (remainder-- > 0) q.count++;
    tasks=[];
    for (const quota of quotas) for (let chunk=0,left=quota.count;left>0;left-=3000,chunk++)
      tasks.push({id:tasks.length,part:quota.id,count:Math.min(3000,left),seed:(quota.id+1)*7919+chunk*104729});
  }
  console.log(JSON.stringify({scene:name,parts:perPart.length,primitives:perPart.reduce((n,p)=>n+p.primitives,0),planned,requested:tasks.reduce((n,t)=>n+t.count,0),workers}));
  if (options.plan === '1') {
    console.log(JSON.stringify(perPart));
    process.exit(0);
  }
  const started = performance.now();
  const results = new Array(tasks.length);
  let next = 0, complete = 0;
  const pool=[];
  try {
    await new Promise((resolve,reject)=>{
      if (tasks.length===0) return reject(new Error('No samples planned'));
      const assign = worker => {
        if (next < tasks.length) worker.postMessage(tasks[next++]);
        if (complete === tasks.length) resolve();
      };
      for(let i=0;i<Math.min(workers,tasks.length);i++) {
        const worker=new Worker(fileURLToPath(import.meta.url),{workerData:{work,name}});
        pool.push(worker);
        worker.on('error',reject);
        worker.on('message',message=>{
          if(message.error) { reject(new Error(message.error)); return; }
          if(!message.ready) {
            results[message.id]=message.data;
            complete++;
            if(complete%25===0 || complete===tasks.length) console.log(`${name}: ${complete}/${tasks.length} chunks`);
          }
          assign(worker);
        });
        worker.on('exit',code=>{if(code!==0 && complete!==tasks.length) reject(new Error(`Bake worker exited ${code}`));});
      }
    });
  } finally { await Promise.all(pool.map(w=>w.terminate())); }
  const length=results.reduce((n,a)=>n+a.length,0);
  const data=new Float32Array(length);
  let offset=0;
  for(const result of results) { data.set(result,offset);offset+=result.length; }
  const count=length/engine.SPLAT_FLOATS;
  if(!Number.isInteger(count) || count===0) throw new Error('Invalid generated splat array');
  const partIds=new Uint32Array(count);
  for(let i=0;i<count;i++) { const id=data[i*engine.SPLAT_FLOATS+3];partIds[i]=id;perPart[id].actual++; }
  const { buildPly }=await import(pathToFileURL(path.join(work,'export.js')));
  const ply=new Uint8Array(await buildPly(data,size).arrayBuffer());
  const endHeader=Buffer.from(ply).indexOf('end_header\n')+'end_header\n'.length;
  const rows=new DataView(ply.buffer,ply.byteOffset+endHeader);
  const lower=[Infinity,Infinity,Infinity],upper=[-Infinity,-Infinity,-Infinity];
  for(let i=0;i<count;i++) for(let axis=0;axis<3;axis++) {
    const v=rows.getFloat32(i*56+axis*4,true);
    if(!Number.isFinite(v)) throw new Error('Non-finite generated position');
    lower[axis]=Math.min(lower[axis],v);upper[axis]=Math.max(upper[axis],v);
  }
  const hashes={};
  for(const file of ['engine.js','export.js','three.js',`scenes/${name}.js`])
    hashes[file]=crypto.createHash('sha256').update(await fs.readFile(path.join(work,file))).digest('hex');
  const metadata={format:'GaussianCakeProceduralSource',version:1,name,count,planned,size,pose_time:0,
    coordinate_system:'right-handed Y-up',bounds:{min:lower,max:upper},camera:cfg.camera,palette:cfg.palette,
    background:{top:cfg.bgTop,bottom:cfg.bgBottom},parts:perPart,
    source:{name:'SyntaxSplat',author:'iamvillain',license:'MIT',path:options.reference??work,hashes,
      dependency:'three.js 0.160.0 (MIT)',lighting:'source baked rest-pose lighting; no dynamic particle emitters'},
    bake_seconds:(performance.now()-started)/1000,ply_sha256:crypto.createHash('sha256').update(ply).digest('hex')};
  await fs.writeFile(path.join(output,`${name}.ply`),ply);
  await fs.writeFile(path.join(output,`${name}.parts.u32`),Buffer.from(partIds.buffer));
  await fs.writeFile(path.join(output,`${name}.json`),JSON.stringify(metadata,null,2)+'\n');
  await fs.copyFile(path.join(work,'LICENSE'),path.join(output,'SYNTAXSPLAT-LICENSE'));
  try { await fs.copyFile(path.join(work,'THREE-LICENSE'),path.join(output,'THREE-LICENSE')); } catch {}
  console.log(JSON.stringify({scene:name,count,bytes:ply.length,seconds:metadata.bake_seconds,bounds:metadata.bounds}));
}
