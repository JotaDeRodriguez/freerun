import { chromium } from 'file:///C:/Users/Juan/AppData/Local/npm-cache/_npx/9833c18b2d85bc59/node_modules/playwright-core/index.mjs';
import { writeFile } from 'node:fs/promises';
const browser = await chromium.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: true,
  args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } });
const errors = [], requested = [];
page.on('pageerror', e => errors.push(e.stack));
page.on('console', m => { if (m.type() === 'error') errors.push(m.text()); });
page.on('request', r => { if (r.url().includes('/models/')) requested.push(r.url()); });
await page.addInitScript(() => {
  const nativeRAF = window.requestAnimationFrame;
  window.requestAnimationFrame = fn => nativeRAF(time => {
    if (window.__exoPause) { window.__exoResume = () => nativeRAF(fn); return; }
    fn(time);
  });
});
await page.route('**/src/main.js*', async route => {
  const response = await route.fetch();
  await route.fulfill({ response, body: await response.text() + '\nwindow.__exoTest={view,scene,renderer,camera,input};\n' });
});
try {
  await page.goto('http://localhost:5181/?stage=training');
  await page.waitForFunction(() => window.__exoTest?.view.ready, null, { timeout: 30000 });
  await page.waitForTimeout(500);
  await page.screenshot({ path: 'tmp-test/exo-game-loaded.png' });
  await page.evaluate(() => { window.__exoPause = true; });
  await page.waitForTimeout(100);
  const results = await page.evaluate(async () => {
    const THREE = await import('/node_modules/three/build/three.module.js');
    const { H } = await import('/src/physics.js');
    const { view, scene, renderer, camera } = window.__exoTest;
    renderer.domElement.dataset.exoTest='main';
    const summary={ready:view.ready, exosuit:!!view.rig.exo, meshes:0, skin:0, poses:[]};
    view.rig.model.traverse(o=>{if(o.isMesh){summary.meshes++;if(o.isSkinnedMesh)summary.skin++;}});
    window.__exoPose = (kind) => {
      const body=window.freerun.body;
      body.releaseRope(0);body.releaseRope(1);
      body.reset(new THREE.Vector3(0,kind==='swing'?12:0,14),Math.PI);
      if(kind==='swing'){body.groundContact=false;body.airTime=1;body.attachRope(0,new THREE.Vector3(0,30,-1));}
      body.ctrl.move.set(0,0,kind==='run'?-1:0);
      const frames=kind==='idle'?45:120;
      for(let i=0;i<frames;i++){body.step(1/120);body.step(1/120);view.update(body.x,body.ropes,body.groundContact,1/60,body);}
      const target=view.rig.B.pelvis.getWorldPosition(new THREE.Vector3());
      camera.position.copy(target).add(new THREE.Vector3(kind==='swing'?2.1:2.4,1.05,3));
      camera.lookAt(target.clone().add(new THREE.Vector3(0,.15,0)));camera.fov=38;camera.updateProjectionMatrix();
      renderer.shadowMap.needsUpdate=true;renderer.render(scene,camera);
      const finite=view.rig.exo.bands.every(b=>[...b.mesh.geometry.attributes.position.array].every(Number.isFinite));
      return {kind,finite,mode:view.mode,pose:view.airT?.state,renderCalls:renderer.info.render.calls,triangles:renderer.info.render.triangles,
        winch:view.rig.exo.winchPoint('l').toArray(),hand:view.rig.B.hand_l.getWorldPosition(new THREE.Vector3()).toArray()};
    };
    return summary;
  });
  for (const pose of ['idle','run','swing']) {
    results.poses.push(await page.evaluate(p=>window.__exoPose(p),pose));
    await page.locator('canvas[data-exo-test="main"]').screenshot({ path: `tmp-test/exo-game-${pose}.png` });
  }
  results.errors=errors;results.requestedModels=requested;
  await writeFile('tmp-test/exo-browser-report.json',JSON.stringify(results,null,2));
  console.log(JSON.stringify(results,null,2));
  if(errors.length || results.poses.some(p=>!p.finite))process.exitCode=1;
} finally { await browser.close(); }
