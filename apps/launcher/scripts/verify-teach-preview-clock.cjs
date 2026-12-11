const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const source = fs.readFileSync(path.join(__dirname, '../renderer/teach-preview-clock.js'), 'utf8');
const TeachPreviewClock = vm.runInNewContext(source + '\nTeachPreviewClock');

function deferred() {
    let resolve;
    const promise = new Promise(done => { resolve = done; });
    return {promise, resolve};
}

test('dragging draws in-flight poses, coalesces moves and leaves the thumb under the pointer', async () => {
    const firstSample = deferred(), drawing = deferred(), finishDraw = deferred();
    const sampled = [], drawn = [];
    const clock = new TeachPreviewClock({
        sample: fraction => {
            sampled.push(fraction);
            return sampled.length === 1 ? firstSample.promise : {duration_s: 1};
        },
        draw: async (_frame, fraction) => {
            drawn.push(fraction);
            if (drawn.length === 1) {
                drawing.resolve();
                await finishDraw.promise;
            }
        },
        onChange() {}, onError(error) { throw error; }
    });
    const pass = clock.scrub(0.1);
    clock.scrub(0.2);
    clock.scrub(0.4);
    firstSample.resolve({duration_s: 1});
    await drawing.promise;
    assert.deepEqual(drawn, [0.1]);
    assert.equal(clock.fraction, 0.4);
    clock.scrub(0.8);
    finishDraw.resolve();
    await pass;
    assert.deepEqual(sampled, [0.1, 0.8]);
    assert.deepEqual(drawn, sampled);
    assert.equal(clock.fraction, 0.8);
});

test('a new selection invalidates a pending scrub from the previous trajectory', async () => {
    const firstSample = deferred(), drawn = [];
    const clock = new TeachPreviewClock({
        sample: fraction => fraction ? firstSample.promise : {duration_s: 1},
        draw: (_frame, fraction) => drawn.push(fraction),
        onChange() {}, onError(error) { throw error; }
    });
    const pass = clock.scrub(0.5);
    clock.scrub(0.9);
    clock.seek(0);
    firstSample.resolve({duration_s: 1});
    await pass;
    assert.deepEqual(drawn, [0]);
    assert.equal(clock.fraction, 0);
});
