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
    await page.setViewportSize({width, height: 880});
    const presets = await page.locator('#preset option:enabled').evaluateAll(items => items.map(x => x.value));
    let runs = 0;
    for (const key of presets) {
        await select(key);
        const expected = ['blocked', 'edge'].includes(key) ? 'Hold' :
            ['close', 'refine', 'edgeExit'].includes(key) ? 'Close route' :
            ['inboard', 'finView', 'lastExit', 'sideCapture'].includes(key) ? 'Tight clearance' : 'Route available';
        const halted = await page.evaluate(() => choices.length > 0 && choices.every(t => !t.passed));
        if (halted) assert.equal(await label('flag'), 'Drive stopped', key);
        else if (key.startsWith('trial')) assert.notEqual(await label('flag'), 'Hold', key);
        else assert.equal(await label('flag'), expected, key);
        if (expected === 'Tight clearance') assert.match(await label('hint'), /smallest planning margins/);
        assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), key);
        assert.equal(await page.locator('#scene polyline').count() === 0, expected === 'Hold', key);
        assert.equal(await page.locator('#trials').isVisible(), expected !== 'Hold', key);
        assert.equal(await page.locator('#replay').isVisible(), expected !== 'Hold', key);
        const stopped = await page.evaluate(() => choices.filter(t => !t.passed).length);
        assert.equal(await page.locator('#stops p').count(), stopped, key);
        if (halted) {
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
            const dock = axes(state).world([-.28, 0]);
            if (t.capture_s && Math.abs(miss(t.samples.at(-1), dock) - t.dock_mm) > 1) return false;
            return t.samples.every(r => r.slice(0, 5).every(Number.isFinite)
                && r[6].every(id => id >= 20 && id <= 27) && typeof r[7] === 'boolean');
        })), key);
        if (complete) {
            assert.match(await label('hint'), /A stays parked while B/, key);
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
            assert(Math.abs(inset - 0.520) < 0.001);
            assert.match(await label('hint'), /A stays parked/);
        }
        if (key === 'pivot') assert(await page.evaluate(() => plan(state).back.length >= 4));
        if (key === 'refine') assert.match(await label('hint'), /between the original edge targets/);
    }
    assert.equal(runs, await page.evaluate(() => trials.length));
    // Use measured drive times only when both legs finished.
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
    await page.press('#cursor', 'End');
    assert.match(await label('runPhase'), /Capture/);
    assert.equal(await page.locator('#motion polyline').count(), 2);
    assert(await page.locator('#waitingIcon').isHidden());
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
    await page.selectOption('#runCam', '1');
    assert(await page.locator('#scrub').isHidden());
    assert.equal(await page.locator('#motion *').count(), 0);
    await page.click('#playRun');
    await page.fill('#heading', '224.9');
    assert.match(await label('hint'), /Geometry only/);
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
    await select('long');
    assert.match(await label('fix'), /shorter capture/);
    await page.click('#fix');
    assert.equal(await page.inputValue('#heading'), '15');
    assert.equal(await label('reason'), 'Northeast corner');

    assert(await page.locator('#trials').isVisible());
    await select('lastExit');
    await page.click('#fix');
    assert.equal(await page.inputValue('#heading'), '286');
    assert.equal(await label('reason'), 'Northwest corner');
    assert(await page.locator('#trials').isVisible());

    await select('detour');
    assert.match(await label('hint'), /A\* adds/);
    await page.click('#fix');
    assert.match(await label('reason'), /corner/);
    await select('blocked');
    assert.match(await label('hint'), /shortest reverse.*east edge/);
    await page.click('[data-u="m"]');
    assert.match(await label('hint'), /3 mm/);
    await page.fill('#e', '0.74');
    assert.match(await label('hint'), /dock position.*east edge/);
    await page.fill('#e', '0.90');
    assert.match(await label('hint'), /61 mm past the east edge/);
    await select('blocked');
    await page.click('#fix');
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

// Runs in the page. Check the output polyline against a second calculation
// of the footprint at 10 mm intervals, including endpoints and the final
// straight. This covers the displayed geometry. It cannot validate steering.
function checkPaths(count) {
    let seed = 56319579;
    const draw = () => ((seed = (Math.imul(1664525, seed) + 1013904223) >>> 0) / 2 ** 32);
    const sign = () => draw() < 0.5 ? 1 : -1;
    const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
    const minimum = {edge: Infinity, wing: Infinity, peer: Infinity, parking: Infinity};
    const counts = {out: 0, in: 0, both: 0, hold: 0};
    const half = 1.2192;
    for (let i = 0; i < count; i++) {
        const h = draw() * 360;
        const sn = Math.sin(h * Math.PI / 180), cs = Math.cos(h * Math.PI / 180);
        const e = (half - 0.035 - 0.145*Math.abs(sn) - 0.425*Math.abs(cs)) * (2*draw() - 1);
        const n = (half - 0.035 - 0.145*Math.abs(cs) - 0.425*Math.abs(sn)) * (2*draw() - 1);
        const corner = ['NE', 'NW', 'SW', 'SE'][i % 4];
        // Include measured stops inside the extra pivot allowance. The
        // controller still needs its moving margin beyond the hatched area.
        const nearEdge = () => sign() * (half - 0.24 - draw()*0.11);
        const along = () => draw()*1.89 - 0.945;
        const peer = i % 3 === 0 ? null : i % 2 === 0 ? [nearEdge(), along()] : [along(), nearEdge()];
        const mode = ['out', 'in', 'both'][Math.floor(i/4) % 3];
        const input = {e, n, h, mode, corner, peer};
        const result = plan(input, true);
        if (result.error) {
            counts.hold++;
            continue;
        }
        counts[mode]++;
        const fail = reason => { throw Error(reason + ' at ' + JSON.stringify(input)); };
        function check(points, obstacle, required = null) {
            if (points.length < 2 || !points.flat().every(Number.isFinite)) fail('Missing path');
            for (let j = 1; j < points.length; j++) {
                const a = points[j-1], b = points[j];
                const steps = Math.max(1, Math.ceil(distance(a, b)/0.01));
                for (let k = 0; k <= steps; k++) {
                    const x = a[0] + (b[0]-a[0])*k/steps, y = a[1] + (b[1]-a[1])*k/steps;
                    const u = Math.abs(sn*(x-e) + cs*(y-n));
                    const v = Math.abs(cs*(x-e) - sn*(y-n));
                    const gap = Math.hypot(Math.max(0, u - 0.145), Math.max(0, v - 0.425)) - 0.100;
                    minimum.wing = Math.min(minimum.wing, gap);
                    minimum.edge = Math.min(minimum.edge, half - Math.max(Math.abs(x), Math.abs(y)) - 0.220);
                    const approaching = required === null && j < points.length - 1;
                    if (gap < (approaching ? 0.065 : 0.006) - 0.0001) fail('Wing clearance');
                    if (minimum.edge < 0.025 - 0.0001) fail('Moving edge margin');
                    if (obstacle) minimum.peer = Math.min(minimum.peer, distance([x,y], obstacle) - 0.270);
                    if (required !== null && j === points.length - 1 && k === steps) {
                        minimum.parking = Math.min(minimum.parking, gap - required);
                    }
                }
            }
            if (!(Math.min(...Object.values(minimum)) >= -0.0001)) fail('Clearance violation');
        }
        if (mode !== 'in') {
            check(result.curve, result.peer, result.requiredGap);
            if (distance(result.curve.at(-1), result.goal) > 0.002) fail('Truncated reverse');
        }
        if (mode !== 'out') check(result.back, result.goal);
    }
    return {counts, minimum};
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
            const {error, goal} = plan({e, n, h, corner, mode});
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
                if (closest !== null && plan({e, n, h: closest, corner, mode}).error) {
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
        const {counts, minimum} = await page.evaluate(checkPaths, count);
        assert(Object.values(counts).every(n => n > 0));
        console.log(count, 'placements', counts, 'smallest margins in metres', minimum);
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
