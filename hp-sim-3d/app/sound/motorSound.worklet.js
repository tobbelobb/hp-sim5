import { MotorMixer } from './motorMixer.js';

registerProcessor('motor-sound', class extends AudioWorkletProcessor {
  constructor() {
    super();
    const mixer = new MotorMixer(sampleRate);
    this.mixer = mixer;
    this.port.onmessage = ({ data }) => {
      if (data.polePairs) mixer.configure(data.polePairs);
      if (data.steps) mixer.push(data.steps);
      if (data.places) mixer.place(data.places);
    };
  }

  process(inputs, [[left, right]]) {
    this.mixer.render(left, right ?? new Float32Array(left.length));
    return true;
  }
});
