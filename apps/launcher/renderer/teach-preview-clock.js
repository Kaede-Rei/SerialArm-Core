// Sampling and drawing can both outlive a UI action. A generation owns both,
// and the last pose is presented before a pass stops or starts over.
class TeachPreviewClock {
    constructor({sample, draw, onChange, onError, now, nextFrame, cancelFrame}) {
        Object.assign(this, {sample, draw, onChange, onError, now, nextFrame, cancelFrame});
        this.generation = 0;
        this.fraction = 0;
        this.playing = false;
        this.repeat = false;
        this.pending = null;
        this.running = false;
        this.frame = null;
    }
    pause() {
        ++this.generation;
        this.pending = null;
        this.playing = false;
        if (this.frame !== null) this.cancelFrame(this.frame);
        this.frame = null;
        this.onChange();
    }
    seek(fraction, play = false) {
        this.pause();
        this.fraction = Math.min(1, Math.max(0, Number(fraction) || 0));
        this.playing = play;
        this.anchor = null;
        this.onChange();
        return this.request(this.fraction);
    }
    scrub(fraction) {
        if (this.playing) this.pause();
        this.fraction = Math.min(1, Math.max(0, Number(fraction) || 0));
        // Finish the current sample and draw it while the pointer is moving.
        // Only the newest waiting position needs another sample.
        return this.request(this.fraction);
    }
    play() {
        return this.seek(this.fraction >= 1 ? 0 : this.fraction, true);
    }
    request(fraction) {
        this.pending = {fraction, generation: this.generation};
        if (!this.running) this.completion = this.pump();
        return this.completion;
    }
    async pump() {
        this.running = true;
        try {
            while (this.pending) {
                const job = this.pending;
                this.pending = null;
                const valid = () => job.generation === this.generation;
                try {
                    const frame = await this.sample(job.fraction, valid);
                    if (!valid() || !frame) continue;
                    await this.draw(frame, job.fraction, valid);
                    if (!valid()) continue;
                    if (this.playing) this.fraction = job.fraction;
                    this.onChange();
                    if (!this.playing) continue;
                    const duration = Number(frame.duration_s);
                    if (!(duration > 0) || job.fraction >= 1 && !this.repeat) {
                        this.pause();
                        continue;
                    }
                    if (this.anchor === null) this.anchor = this.now() - job.fraction * duration * 1000;
                    this.frame = this.nextFrame(() => {
                        this.frame = null;
                        if (!valid()) return;
                        if (job.fraction >= 1) {
                            this.anchor = null;
                            this.request(0);
                        } else {
                            this.request(Math.min(1, (this.now() - this.anchor) / (duration * 1000)));
                        }
                    });
                } catch (error) {
                    if (valid()) { this.pause(); this.onError(error); }
                }
            }
        } finally {
            this.running = false;
        }
    }
}
