// The clip of the firmware's guess: it plays while it is in view, and the chart below follows it
const clip = document.getElementById('guess');
const chart = document.querySelector('.chart');
const playhead = chart.querySelector('.playhead');
const start = Number(chart.dataset.start);
const end = Number(chart.dataset.end);
const seconds = Number(chart.dataset.seconds);
const SPEED = 0.4; // of real time

function follow() {
  const part = Math.min(1, clip.currentTime * SPEED / seconds);
  playhead.removeAttribute('hidden');
  playhead.setAttribute('transform', `translate(${start + (end - start) * part} 0)`);
  if (!clip.paused) requestAnimationFrame(follow);
}
clip.addEventListener('play', follow);
clip.addEventListener('seeked', follow);

let stoppedByVisitor = false;
let leaving = false;
clip.addEventListener('pause', () => {
  stoppedByVisitor = !leaving;
  leaving = false;
});
clip.addEventListener('play', () => { stoppedByVisitor = false; });

if (!matchMedia('(prefers-reduced-motion: reduce)').matches) {
  new IntersectionObserver(([{ isIntersecting }]) => {
    if (isIntersecting && !stoppedByVisitor) clip.play().catch(() => {});
    else if (!isIntersecting && !clip.paused) {
      leaving = true;
      clip.pause();
    }
  }, { threshold: 0.5 }).observe(clip);
}
