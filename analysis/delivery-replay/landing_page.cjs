// Optional verification for the generated offline page. The rover and page
// themselves do not need Node or Playwright. See README for the setup.
const {chromium} = require('playwright');
const assert = require('node:assert/strict');
const {resolve} = require('node:path');
const {pathToFileURL} = require('node:url');

async function controls(page, width) {
    const settled = () => page.waitForSelector('#dial[aria-busy="false"]');
    const select = async key => {
        await page.selectOption('#preset', key);
        await settled();
    };
    const label = id => page.locator('#' + id).innerText();
    const checkRoutes = async expected => {
        const visible = await page.evaluate(() => ['A', 'B'].filter(id => {
            const line = document.querySelector('.guide' + id + ' .routeLine');
            return line && line.getTotalLength() > 0 && line.checkVisibility({opacityProperty: true, visibilityProperty: true});
        }).join(''));
        assert.equal(visible, expected);
    };
    await page.setViewportSize({width, height: 880});
    const presets = await page.locator('#preset option:enabled').evaluateAll(items => items.map(x => x.value));
    let runs = 0;
    for (const key of presets) {
        await select(key);
        const holds = key === 'offPad';
        const {expected, measured, partial, halted} = await page.evaluate(() => {
            const a = plan(state, true);
            const halted = choices.length > 0 && choices.every(t => !t.passed);
            const expected = a.error ? 'Hold' : a.captureError ? 'A only' : halted ? 'Drive stopped' :
                a.supportRisk ? 'Check support' : a.goal && a.clearance < 0.34 ? 'Close route' :
                a.narrow ? 'Tight clearance' : 'Route available';
            return {expected, measured: choices.length > 0, partial: !!a.captureError, halted};
        });
        assert.equal(expected === 'Hold', holds, key);
        assert.equal(await label('flag'), expected, key);
        if (expected === 'Tight clearance') assert.match(await label('hint'), /Tight turns need accurate tracking/);
        assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), key);
        assert.equal(await page.locator('#scene polyline').count() === 0, expected === 'Hold', key);
        const mode = await page.evaluate(() => state.mode);
        await checkRoutes(holds ? '' : partial ? 'A' : {out: 'A', in: 'B', both: 'AB'}[mode]);
        assert.equal(await page.locator('#trials').isVisible(), measured, key);
        assert.equal(await page.locator('#replay').isVisible(), measured, key);
        if (['rimEast', 'rimWest', 'southCorner', 'westCorner', 'blockedB', 'roundFin'].includes(key)) {
            assert.equal(await page.locator('#measures tr').count(), 2, key);
            assert(await page.locator('#postRelease').isVisible(), key);
            const result = await page.evaluate(() => {
                const a = plan(state, true);
                return [a.goal.map(Math.sign), a.choice, a.transit, a.supportRisk,
                    choices.every(t => t.saved_enu_m && t.post_release && t.passed === !a.captureError)];
            });
            const quadrant = {southCorner: [1, -1], westCorner: [-1, -1], blockedB: [-1, -1]};
            assert.deepEqual(result, [quadrant[key] || [1, 1], 0, key === 'roundFin',
                ['rimEast', 'rimWest'].includes(key), true], key);
            if (key === 'blockedB') {
                assert.equal(expected, 'A only');
                assert.match(await label('stops'), /no drive commands/);
                assert(await page.locator('[data-stage="2"]').isDisabled());
            }
        }
        const stopped = await page.evaluate(() => choices.filter(t => !t.passed).length);
        assert.equal(await page.locator('#stops p').count(), stopped, key);
        if (halted && !partial) {
            assert.match(await label('hint'), /every recorded drive stopped/);
            if (key.startsWith('trial')) {
                const group = await page.locator('#preset option:checked').evaluate(o => o.parentElement.label);
                assert.equal(group, 'Stopped in Gazebo', key);
            }
            // Show the measured stop. Scrubbing must never complete the drawn path for it.
            assert(await page.evaluate(() => choices.every(run => {
                const old = recording;
                recording = run;
                showTick(run.samples.length - 1);
                const atHold = document.getElementById('runPhase').textContent.endsWith('On hold');
                clearRun();
                recording = old;
                return atHold;
            })), key);
        }
        const complete = await page.evaluate(() => choices.filter(t => t.passed && t.mode === 'both').length);
        assert.equal(await page.locator('#clockReport strong').count(), complete, key);
        assert.equal(await page.locator('#clockReport .unload').count(), complete, key);
        assert.equal(await page.locator('#driveBudget').isVisible(), complete > 0, key);
        runs += await page.locator('#runCam option').count();
        assert(await page.evaluate(() => choices.every(t => {
            const split = Math.round((t.delivery_s || 0) * 10);
            if (t.samples.length !== split + Math.round((t.capture_s || 0) * 10)) return false;
            const miss = (r, goal) => Math.hypot(r[0] - goal[0]*1000, r[1] - goal[1]*1000);
            if (split && Math.abs(miss(t.samples[split - 1], t.target_m) - t.park_mm) > 1) return false;
            if (t.saved_enu_m && Math.abs(miss(t.samples[split - 1], t.saved_enu_m) - t.saved_mm) > 0.72) return false;
            const dock = axes(state).world([-.28, 0]);
            if (t.capture_s && Math.abs(miss(t.samples.at(-1), dock) - t.dock_mm) > 1) return false;
            return t.samples.every(r => r.slice(0, 5).every(Number.isFinite)
                && r[6].every(id => id >= 20 && id <= 27) && typeof r[7] === 'boolean');
        })), key);
        if (complete) {
            assert.match(await label('hint'), /B waits until A parks/, key);
            // In an exchange the blue rover stays at its measured stop.
            // B starts from an earlier flight. Never join these two tracks.
            assert(await page.evaluate(() => {
                const run = choices.find(t => t.passed && t.mode === 'both');
                const split = Math.round(run.delivery_s * 10);
                const old = recording;
                recording = run;
                const parked = i => {
                    showTick(i);
                    const dot = document.getElementById('parkedRover');
                    return dot && [Number(dot.getAttribute('cx')), Number(dot.getAttribute('cy'))];
                };
                const prior = parked(split - 1);
                const first = parked(split);
                const end = parked(run.samples.length - 1);
                const p = run.samples[split - 1].slice(0, 2).map(v => v / 1000);
                clearRun();
                recording = old;
                return !prior && first && end &&
                    first[0] === end[0] && first[1] === end[1] &&
                    Math.hypot(first[0] - X(p), first[1] - Y(p)) < 0.01;
            }), key);
        }
        if (key === 'inboard' || key === 'finView') {
            const inset = await page.evaluate(() => edge(plan(state).goal));
            assert(Math.abs(inset - (key === 'finView' ? 0.125 : 0.3048)) < 0.001, key);
            assert.match(await label('hint'), /B waits until A parks/);
        }
        if (key === 'pivot') assert(await page.evaluate(() => plan(state).back.length >= 4));
        if (key === 'refine') assert.equal(await label('reason'), 'Northwest corner');
    }
    assert.equal(runs, await page.evaluate(() => trials.length));
    // Scrubbing A to a complete stop saves even if B cannot leave. A
    // camera replay must save the measured fix, not the target or truth.
    await select('blockedB');
    await page.press('#position', 'End');
    assert(await page.evaluate(() => lastStop.source === 'Plan' && length2(plan(state).goal, lastStop.p) < 1e-7));
    await page.click('#playRun');
    await page.waitForFunction(() => !$('scrub').hidden);
    await page.press('#cursor', 'End');
    assert.match(await label('runPhase'), /parked, B blocked/);
    const fix = await page.evaluate(() => {
        const t = recording.samples.at(-1);
        return [lastStop.source, lastStop.p, recording.saved_enu_m, [t[0]/1000,t[1]/1000]];
    });
    assert.equal(fix[0], 'Gazebo');
    assert.deepEqual(fix[1], fix[2]);
    assert.notDeepEqual(fix[1], fix[3]);
    await select('offPad');
    assert.deepEqual(await page.evaluate(() => lastStop.p), fix[1]);
    await page.reload();
    await settled();
    assert.deepEqual(await page.evaluate(() => lastStop.p), fix[1]);
    await page.click('#reuseStop');
    await settled();
    assert.deepEqual(await page.evaluate(() => [state.mode, state.peer]), ['in', fix[1]]);
    await page.click('#reuseBoth');
    await settled();
    assert.deepEqual(await page.evaluate(() => [state.mode, state.peer, state.fixedA]), ['both', fix[1], null]);
    await page.click('#random');
    await settled();
    assert.deepEqual(await page.evaluate(() => [state.mode, state.peer, lastStop.p]), ['both', fix[1], fix[1]]);
    await page.click('#forgetStop');
    assert(await page.locator('#lastPark').isHidden());
    assert(await page.evaluate(() => localStorage.getItem(stopKey) === null));
    // The two blue and orange paths may share pavement. The waiting
    // location during delivery and the final stop during capture are
    // the only peer obstacles. Test both the path and the visible disks.
    await select('northRim');
    await checkRoutes('AB');
    assert(await page.evaluate(() => {
        const [outline, line] = document.querySelectorAll('.guideB polyline');
        return getComputedStyle(line).strokeDasharray !== 'none' &&
            getComputedStyle(outline).strokeDasharray === getComputedStyle(line).strokeDasharray;
    }));
    assert(await page.evaluate(() => {
        const {a, split, out} = previewPath;
        const cross = (p,q,r) => (q[0]-p[0])*(r[1]-p[1]) - (q[1]-p[1])*(r[0]-p[0]);
        const intersects = (p,q,r,s) => cross(p,q,r)*cross(p,q,s) < 0 && cross(r,s,p)*cross(r,s,q) < 0;
        if (!out.slice(2).some((p,i) => a.back.slice(1,-1).some((q,j) =>
            intersects(out[i+1],p,a.back[j],q)))) return false;
        const center = id => {
            const m = document.querySelector('[data-rover="'+id+'"]').transform.baseVal.consolidate().matrix;
            return [m.e,m.f];
        };
        const at = (id,p) => length2(center(id), [X(p),Y(p)]) < 0.001;
        const waiting = document.querySelector('#waitingIcon g').getAttribute('transform');
        for (let i = 0; i <= 1000; i++) {
            showPlan(i);
            if (i < split) {
                if (document.querySelector('[data-rover="B"]') ||
                    document.querySelector('#waitingIcon g').getAttribute('transform') !== waiting ||
                    !at('A',progressOn(out,i/split))) return false;
            } else if (!at('A',a.goal) || !at('B',progressOn(a.back,(i-split)/(1000-split)))) return false;
        }
        return at('B',a.station);
    }));
    await checkRoutes('AB');
    await page.click('#stages [data-stage="1"]');
    assert(await page.locator('#waitingIcon').isVisible());
    await checkRoutes('AB');
    await page.click('#stages [data-stage="2"]');
    assert(await page.locator('#waitingIcon').isHidden());
    await checkRoutes('AB');
    await page.press('#position', 'Home');
    await page.click('#preview');
    await page.waitForFunction(() => previewTimer && +document.getElementById('position').value > 0);
    await checkRoutes('AB');
    await page.click('#preview');
    assert(await page.evaluate(() => !previewTimer));
    await page.press('#position', 'End');
    await checkRoutes('AB');
    await select('southTurn');
    assert(await page.evaluate(() => !plan(state).error && plan(state,true).bandUse));
    await select('northRim');
    assert.match(await label('hint'), /A’s rim starts 78 mm from the edge/);
    assert(await page.evaluate(() => {
        const a = plan(state,true);
        return !a.error && edge(a.station)-roverRadius < edgeReserve && a.bandUse;
    }));
    await select('straightLane');
    assert(await page.evaluate(() => {
        const a = plan(state);
        return a.goal.every(x => x > .8) && a.routeLength < 1.45 && a.back.length === 3;
    }));
    await page.click('#keepA');
    assert(await page.locator('#fixedPoint').isVisible());
    assert(await page.locator('#sequence').isHidden());
    await checkRoutes('B');
    assert(await page.locator('#trials').isHidden());
    assert(await page.evaluate(() => plan(state).routeLength < 1.45));
    await select('sameStop');
    assert.doesNotMatch(await label('hint'), /lowering allowance/);
    assert(await page.evaluate(() => choices.length === 2 && choices.every(t =>
        t.fixedA && t.mode === 'in' && !t.delivery_s && t.capture_s > 0)));
    await page.fill('#parkedE', '-1.50');
    assert(await page.locator('#trials').isHidden());
    assert(await page.locator('#replay').isHidden());
    await select('sameStop');
    assert(await page.evaluate(() => {
        const a = plan(state);
        return !a.error && a.fixedA && !a.goal && a.routeLength > 1.45 && a.routeLength < 1.85 &&
            a.back.every(p => p[1] > state.n);
    }));
    await page.click('[data-u="m"]');
    await page.fill('#parkedE', '-0.9144');
    assert.equal(await label('flag'), 'Hold');
    await page.fill('#parkedE', '-1.155');
    assert.match(await label('reason'), /A needs more space/);
    await page.click('#keepA');
    assert(await page.locator('#fixedPoint').isHidden());
    assert(await page.evaluate(() => !plan(state).error && !state.fixedA));
    await page.click('[data-u="ft"]');

    await select('apollo');
    const clock = page.locator('#driveBudget');
    assert(await clock.isVisible());
    const drive = await page.evaluate(() => timedRuns[0].delivery_s + timedRuns[0].capture_s);
    const initial = await label('clockReport');
    assert(initial.includes('at most ' + (240 - 122.04 - drive).toFixed(2) + ' s left'));
    await page.fill('#extraSeconds', '15');
    assert((await label('clockReport')).includes((240 - 122.04 - drive - 15).toFixed(2) + ' s left'));
    assert.match(await label('clockReport'), /at most/);
    const parking = await page.evaluate(() => timedRuns[0].delivery_s);
    const unload = page.locator('#clockReport .unload').first();
    assert((await unload.innerText()).includes('less than ' + (60 - parking).toFixed(1) + ' s'));
    await page.fill('#unloadSeconds', '12');
    assert((await label('clockReport')).includes((240 - 122.04 - drive - 15 - 12).toFixed(2) + ' s left'));
    assert(!(await label('clockReport')).includes('at most'));
    assert((await unload.innerText()).includes((parking + 12).toFixed(2) + ' s'));
    await page.fill('#unloadSeconds', (59.99 - parking).toFixed(2));
    assert(!(await unload.evaluate(el => el.classList.contains('over'))));
    await page.fill('#unloadSeconds', (60 - parking).toFixed(2));
    assert(await unload.evaluate(el => el.classList.contains('over')));
    assert.match(await unload.innerText(), /reaches or exceeds/);
    await page.fill('#unloadSeconds', '-1');
    assert.match(await label('clockReport'), /nonnegative/);
    await page.fill('#unloadSeconds', '0');
    await page.fill('#limitSeconds', '100');
    assert.match(await label('clockReport'), /s over/);
    await page.fill('#flightSeconds', '-1');
    assert.match(await label('clockReport'), /nonnegative/);
    await page.click('#reset');
    assert.equal(await label('clockReport'), initial);
    // Alter a single input. A timing measured on the original route must
    // disappear even if the new placement uses exactly the same corner.
    // Rapidly replacing a pose must cancel unfinished heading searches.
    await page.evaluate(() => {
        for (const key of ['strip', 'long', 'edge', 'fin', 'far']) {
            const preset = document.getElementById('preset');
            preset.value = key;
            preset.dispatchEvent(new Event('change'));
            if (document.getElementById('dial').getAttribute('aria-busy') !== 'true' ||
                !document.getElementById('fix').hidden) throw Error('Stale heading suggestion');
        }
    });
    await settled();
    assert(await page.evaluate(() => {
        const expected = sweep(state);
        return expected.open.every((x, i) => available.open[i] === x);
    }));
    assert.equal(await page.locator('#measures tr').count(), 2);
    await page.click('#playRun');
    await page.waitForFunction(() => Number(document.querySelector('#cursor').value) > 1);
    await page.press('#cursor', 'Home');
    assert.match(await label('runPhase'), /Delivery/);
    await checkRoutes('AB');
    await page.press('#cursor', 'End');
    assert.match(await label('runPhase'), /Capture/);
    await checkRoutes('AB');
    assert.equal(await page.locator('#motion polyline').count(), 2);
    assert(await page.locator('#waitingIcon').isHidden());
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
    await page.selectOption('#runCam', '1');
    assert(await page.locator('#scrub').isHidden());
    assert.equal(await page.locator('#motion *').count(), 0);
    await page.click('#playRun');
    await page.fill('#heading', '224.9');
    assert.match(await label('hint'), /Geometry only/);
    await checkRoutes('AB');
    assert(await page.locator('#trials').isHidden());
    assert(await clock.isHidden());
    assert(await page.locator('#replay').isHidden());
    assert(await page.evaluate(() => !runTimer && !recording));
    assert.equal(await page.locator('#motion *').count(), 0);
    await select('far');
    await page.selectOption('#corner', 'NW');
    assert(await page.locator('#trials').isHidden());
    await select('creep');
    assert.equal(await label('reason'), 'Northeast corner');
    assert.match(await label('hint'), /first turn/);
    await select('opposite');
    assert.equal(await label('reason'), 'Southwest corner');
    await select('pass');
    assert.match(await label('hint'), /A\* adds/);
    assert.equal(await page.inputValue('#corner'), 'point');
    assert.equal(await page.locator('#measures tr').count(), 2);
    await page.fill('#waitingE', '0.5');
    assert(await page.locator('#replay').isHidden());
    assert(await page.locator('#trials').isHidden());
    // No heading change is necessary when the current return is already short.
    await select('long');
    assert(await page.evaluate(() => plan(state).routeLength < 1.6));
    assert(await page.locator('#fix').isHidden());
    await select('shortcut');
    assert.equal(await label('reason'), 'Northeast corner');
    assert(await page.locator('#trials').isVisible());
    await select('lastExit');
    assert.match(await label('reason'), /corner/);
    await select('westTurn');
    assert(await page.locator('#trials').isVisible());

    await select('detour');
    await checkRoutes('AB');
    await select('blocked');
    await checkRoutes('A');
    assert.notEqual(await label('flag'), 'Hold');
    await page.click('[data-u="m"]');
    assert.match(await label('hint'), /11 mm/);
    await page.fill('#e', '0.74');
    assert.notEqual(await label('flag'), 'Hold');
    await page.fill('#e', '0.90');
    assert.match(await label('hint'), /61 mm past the east edge/);
    // Every orientation overlaps B here. The dial can still suggest
    // a release for A when the selected outward heading misses the pad.
    await page.evaluate(() => setFrom({e:-3.5*FT,n:3*FT,h:270,mode:'both',corner:'NW'}));
    await settled();
    assert.equal(await label('flag'), 'Hold');
    assert.match(await label('fix'), /Try delivery only/);
    await page.click('#fix');
    await settled();
    assert.equal(await label('flag'), 'A only');
    await checkRoutes('A');

    // A can still move and save a stop if B cannot fit at the dock.
    await page.evaluate(() => setFrom({
        e:-0.9487597935,n:0.8171515550,h:325.713634221,mode:'both',corner:'NW'
    }));
    await settled();
    assert.equal(await label('flag'), 'A only');
    assert.match(await label('reason'), /dock still blocked/);
    assert.match(await label('hint'), /too little space for B/);
    await checkRoutes('A');

    // A sideways exit makes room at the station on this landing,
    // even though B still has no approach past the wing.
    await page.evaluate(() => setFrom({
        e:-0.3714968265,n:0.8684268012,h:333.439725386,mode:'both',corner:'NW'
    }));
    await settled();
    assert.equal(await label('flag'), 'A only');
    assert.equal(await label('reason'), 'Short clearing stop');
    await checkRoutes('A');

    await select('offPad');
    const previous = await page.inputValue('#heading');
    await page.click('#fix');
    assert.notEqual(await page.inputValue('#heading'), previous);
    assert.notEqual(await label('flag'), 'Hold');

    await select('southeast');
    assert.equal(await label('reason'), 'Northeast corner');
    assert.equal(await page.locator('#measures tr').count(), 2);
    await page.click('#nextCapture');
    assert(await page.locator('#trials').isHidden());
    assert.equal(await page.getAttribute('[data-mode="in"]', 'aria-pressed'), 'true');
    await page.click('[data-u="m"]');
    for (const id of ['waitingE', 'waitingN']) {
        assert(Math.abs(Number(await page.inputValue('#' + id)) - 0.8642) < 0.001);
    }
    for (const id of ['waitingE', 'waitingN', 'e', 'n']) await page.fill('#' + id, '0');
    await page.press('#n', 'Enter');
    assert.equal(await label('flag'), 'Hold');
    await page.fill('#waitingE', '0.9');
    await page.fill('#waitingN', '0.9');
    await page.press('#waitingN', 'Enter');
    assert.equal(await label('flag'), 'Route available');
    await page.click('#reset');
    console.log(width, 'px,', presets.length, 'examples and handoff passed');
}

// Runs in the page. Independently check every displayed segment, including
// the final straight. This checks the geometry, not the actual steering.
function checkPaths([count, sample]) {
    const uniform = sample === 'full' || sample === 'edge';
    let seed = uniform ? 234515 : 56319579;
    const draw = () => ((seed = (Math.imul(1664525, seed) + 1013904223) >>> 0) / 2 ** 32);
    const sign = () => draw() < 0.5 ? 1 : -1;
    const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
    function pointSegment([x,y], [u,v], [p,q]) {
        const dx = p - u, dy = q - v;
        const norm = dx*dx + dy*dy;
        const t = norm ? Math.min(1, Math.max(0, ((x-u)*dx + (y-v)*dy)/norm)) : 0;
        return Math.hypot(u + t*dx - x, v + t*dy - y);
    }
    // Split where the nearest aircraft feature changes. Between two
    // cuts the vector from the rectangle to the rover varies linearly.
    const outside = (x, radius) => x - Math.min(radius, Math.max(-radius, x));
    const offset = ([x,y]) => [outside(x, 0.145), outside(y, 0.425)];
    function wingDistance(a, b) {
        const cuts = [0, 1];
        for (const [i,r] of [[0,0.145], [1,0.425]]) {
            if (a[i] === b[i]) continue;
            for (const boundary of [-r,r]) {
                const t = (boundary-a[i]) / (b[i]-a[i]);
                if (t > 0 && t < 1) cuts.push(t);
            }
        }
        cuts.sort((x,y) => x-y);
        let from = offset(a), clearance = Infinity;
        for (const t of cuts.slice(1)) {
            const to = offset([a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])]);
            clearance = Math.min(clearance, pointSegment([0,0], from, to));
            from = to;
        }
        return clearance;
    }
    const minimum = {edge: Infinity, wing: Infinity, peer: Infinity, parking: Infinity};
    const counts = {out: 0, in: 0, both: 0, partial: 0, hold: 0};
    const release = {outside: 0, overlap: 0, other: 0};
    const handoffs = [0, 15, 45, 80].map(mm => ({mm, routes: 0, holds: 0}));
    const half = 1.2192;
    for (let i = 0; i < count; i++) {
        // Reproduce the random-position button without rerolling an
        // inconvenient landing. On the edge, put the center on each side.
        let e, n, h, peer = null, mode = 'both', corner = 'NW';
        if (uniform) {
            e = (2*draw()-1)*half;
            n = (2*draw()-1)*half;
            h = 360*draw();
            if (sample === 'edge') {
                if (i%2) e = i%4 === 1 ? half : -half;
                else n = i%4 === 2 ? half : -half;
            }
        } else {
            h = draw()*360;
            const sn = Math.sin(h * Math.PI / 180), cs = Math.cos(h * Math.PI / 180);
            e = (half - 0.035 - 0.145*Math.abs(sn) - 0.425*Math.abs(cs)) * (2*draw() - 1);
            n = (half - 0.035 - 0.145*Math.abs(cs) - 0.425*Math.abs(sn)) * (2*draw() - 1);
            corner = ['NE', 'NW', 'SW', 'SE'][i % 4];
            const nearEdge = () => sign() * (half - 0.101 - draw()*0.25);
            const along = () => draw()*1.89 - 0.945;
            peer = i % 3 === 0 ? null : i % 2 === 0 ? [nearEdge(), along()] : [along(), nearEdge()];
            mode = ['out', 'in', 'both'][Math.floor(i/4) % 3];
        }
        const sn = Math.sin(h * Math.PI / 180), cs = Math.cos(h * Math.PI / 180);
        const input = {e, n, h, mode, corner, peer};
        const fail = reason => { throw Error(reason + ' at ' + JSON.stringify(input)); };
        const result = plan(input, true);
        if (result.error) {
            counts.hold++;
            if (mode !== 'in') {
                const dock = [e + 0.280*sn, n + 0.280*cs];
                if (dock.some(v => Math.abs(v) > half - 0.100 - 1e-6)) release.outside++;
                else if (result.peer && distance(dock, result.peer) < 0.206001) release.overlap++;
                else {
                    release.other++;
                    fail('Delivery lost a clear start. ' + result.error);
                }
            }
            continue;
        }
        if (result.captureError && (!result.goal || result.back.length)) fail('Incomplete handoff');
        counts[result.captureError ? 'partial' : mode]++;
        function check(points, obstacle, required = null, close = false) {
            if (points.length < 2 || !points.flat().every(Number.isFinite)) fail('Missing path');
            const local = ([x,y]) => [sn*(x-e) + cs*(y-n), cs*(x-e) - sn*(y-n)];
            // The square is convex, so endpoints alone determine the edge margin.
            for (const [x,y] of points) {
                minimum.edge = Math.min(minimum.edge, half - Math.max(Math.abs(x), Math.abs(y)) - 0.100);
            }
            for (let j = 1; j < points.length; j++) {
                const a = points[j-1], b = points[j];
                const gap = wingDistance(local(a), local(b)) - 0.100;
                minimum.wing = Math.min(minimum.wing, gap);
                const approaching = required === null && j < points.length - 1;
                if (gap < (approaching && !close ? 0.016 : 0.006) - 0.0001) fail('Wing clearance');
                if (obstacle) {
                    const separation = pointSegment(obstacle, a, b);
                    // A may leave an initially tight pair by opening the
                    // gap. Once clear it cannot return to that separation.
                    const floor = close ? 0.206 : required === null ? 0.270 : Math.min(0.270, distance(a, obstacle));
                    minimum.peer = Math.min(minimum.peer, separation - Math.max(0.206, floor));
                }
            }
            if (required !== null) {
                const endGap = Math.hypot(...offset(local(points.at(-1)))) - 0.100;
                minimum.parking = Math.min(minimum.parking, endGap - required);
            }
            if (!(Math.min(...Object.values(minimum)) >= -0.0001)) fail('Clearance violation');
        }
        if (mode !== 'in') {
            check(result.curve, result.peer, result.requiredGap, result.closeA);
            if (distance(result.curve.at(-1), result.goal) > 0.002) fail('Truncated reverse');
        }
        if (mode !== 'out' && !result.captureError) check(result.back, result.goal, null, result.closeB);
        if (mode !== 'both' || result.captureError) continue;

        // A has stopped. B must use the reported obstacle, including a
        // changed stop, and never the route A drove to get there. Sweep
        // directions independently of the random placement sequence.
        const angle = (137 * i % 360) * Math.PI / 180;
        for (const entry of handoffs) {
            const fixedA = [result.goal[0] + entry.mm * Math.cos(angle) / 1000,
                            result.goal[1] + entry.mm * Math.sin(angle) / 1000];
            const pickup = plan({...input, mode: 'in', fixedA}, true);
            if (pickup.error) {
                if (!entry.mm) fail('Exact handoff lost the planned approach');
                entry.holds++;
                continue;
            }
            if (!pickup.fixedA || distance(pickup.fixedA, fixedA) > 1e-6 ||
                distance(pickup.back[0], result.peer) > 1e-6 ||
                distance(pickup.back.at(-1), result.station) > 1e-6) fail('Wrong handoff endpoints');
            check(pickup.back, fixedA, null, pickup.closeB);
            entry.routes++;
        }
    }
    return {counts, release, minimum, handoffs};
}

// Match the supported placements in landing_check.py on both offline
// pages. Compare individual decisions so that gains cannot mask losses.
function placementResults(checkHeadings = false) {
    const advice = {hold: [0, 0, 0], edge: [0, 0, 0]};
    let seed = 5871;
    const draw = () => ((seed = (Math.imul(1664525, seed) + 1013904223) >>> 0) / 2 ** 32);
    const results = {out: [], in: [], both: []};
    for (let i = 0; i < 3000; i++) {
        const h = 360 * draw(), r = h * Math.PI / 180;
        const sn = Math.abs(Math.sin(r)), cs = Math.abs(Math.cos(r));
        const e = (1.2192 - 0.035 - 0.145*sn - 0.425*cs) * (2*draw() - 1);
        const n = (1.2192 - 0.035 - 0.145*cs - 0.425*sn) * (2*draw() - 1);
        const corner = ['NE', 'NW', 'SW', 'SE'][i % 4];
        for (const mode of Object.keys(results)) {
            const attempt = plan({e, n, h, corner, mode});
            const {goal} = attempt;
            const error = attempt.error || attempt.captureError;
            const atCorner = goal && Math.abs(Math.abs(goal[0]) - Math.abs(goal[1])) < 0.00001;
            results[mode].push(error ? 0 : atCorner ? 2 : 1);
            if (checkHeadings && mode === 'both' && (error || !atCorner)) {
                const kind = error ? 'hold' : 'edge';
                const scan = sweep({e, n, h, corner, mode});
                const mask = error ? scan.open : scan.corners;
                const widths = [0, 2, 5];
                const degrees = widths.map(radius => mask.map((ok, j) => {
                    for (let offset = -radius; offset <= radius; offset++) {
                        if (!mask[(j + offset + 360) % 360]) return false;
                    }
                    return ok;
                }));
                const closest = suggestedHeading(mask, h);
                if (closest === null ? mask.some(Boolean) :
                    !degrees[degrees[1].some(Boolean) ? 1 : 0][closest]) {
                    throw Error('Incorrect heading advice at placement ' + i);
                }
                const suggested = closest === null ? null : plan({e, n, h: closest, corner, mode});
                if (suggested && (suggested.error || suggested.captureError)) {
                    throw Error('Suggested route failed at placement ' + i);
                }
                degrees.forEach((set, j) => {
                    if (set.some(Boolean)) advice[kind][j]++;
                });
            }
        }
    }
    return {results, advice};
}

async function main() {
    const file = resolve(process.argv[2] || __dirname + '/dist/landing-lab.html');
    const count = Number(process.argv[3] || '12000');
    assert(Number.isSafeInteger(count) && count >= 12);
    const browser = await chromium.launch({executablePath: process.env.CHROME_BIN});
    try {
        const page = await browser.newPage({offline: true});
        const errors = [];
        page.on('pageerror', error => errors.push(error.message));
        page.on('request', req => {
            if (!/^(file|data):/.test(req.url())) errors.push(req.url());
        });
        await page.goto(pathToFileURL(file).href);
        for (const width of [1360, 390]) await controls(page, width);
        const {counts, minimum, handoffs} = await page.evaluate(checkPaths, [count, 'supported']);
        if (count > 200) assert(Object.values(counts).every(n => n > 0));
        assert(handoffs.every(h => h.routes + h.holds === counts.both));
        console.log('Capture from a measured A stop, offsets in mm', handoffs);
        console.log(count, 'placements', counts, 'smallest margins in metres', minimum);
        for (const sample of ['full', 'edge']) {
            const size = sample === 'full' ? count : Math.ceil(count/2);
            const test = await page.evaluate(checkPaths, [size, sample]);
            assert.equal(test.counts.hold, test.release.outside + test.release.overlap);
            assert.equal(test.counts.both + test.counts.partial + test.counts.hold, size);
            console.log(sample, size, test.counts, test.release, test.minimum);
        }
        if (process.argv[4]) {
            const {results: after, advice} = await page.evaluate(placementResults, true);
            console.log('Alternate heading at same center, radius 0, 2 and 5 degrees', advice);
            await page.goto(pathToFileURL(resolve(process.argv[4])).href);
            const {results: before} = await page.evaluate(placementResults, false);
            for (const mode of Object.keys(after)) {
                const totals = rows => ({
                    planned: rows.filter(Boolean).length,
                    corners: rows.filter(x => x === 2).length,
                });
                console.log(mode, 'previous', totals(before[mode]), 'current', totals(after[mode]));
                before[mode].forEach((ok, i) =>
                    assert(!ok || after[mode][i], 'Lost ' + mode + ' at placement ' + i));
            }
        }
        assert.deepEqual(errors, []);
    } finally {
        await browser.close();
    }
}

main().catch(error => {
    console.error(error);
    process.exitCode = 1;
});
