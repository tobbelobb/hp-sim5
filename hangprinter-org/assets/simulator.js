// The page owns scrolling until the visitor chooses to interact with the frame.
const container = document.getElementById('simulator');
const frame = container.querySelector('iframe');
const activate = container.querySelector('.activate-simulator');
const leave = container.querySelector('.leave-simulator');

function setActive(active) {
  frame.inert = !active;
  activate.hidden = active;
  leave.hidden = !active;
}

function returnToPage() {
  setActive(false);
  activate.focus({ preventScroll: true });
}

function onEscape(event) {
  if (event.key === 'Escape' && !event.defaultPrevented && !frame.inert &&
      !document.fullscreenElement && !frame.contentDocument?.querySelector('dialog[open]')) {
    returnToPage();
  }
}

setActive(false);
activate.addEventListener('click', () => {
  setActive(true);
  frame.focus({ preventScroll: true });
});
leave.addEventListener('click', returnToPage);
document.addEventListener('keydown', onEscape);
frame.addEventListener('load', () => frame.contentDocument?.addEventListener('keydown', onEscape));
function onPageInteraction(event) {
  if (!container.contains(event.target) && !event.target.closest('.theme-toggle')) setActive(false);
}
document.addEventListener('pointerdown', onPageInteraction);
document.addEventListener('focusin', onPageInteraction);
new IntersectionObserver(([entry]) => {
  if (!entry.isIntersecting && !document.fullscreenElement) setActive(false);
}).observe(frame);
