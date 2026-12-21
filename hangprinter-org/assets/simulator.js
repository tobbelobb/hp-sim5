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
// Controls that the first click should reach. The canvas is left out: a
// click there only activates, so it cannot start an accidental drag.
const CONTROLS = 'button, a[href], summary, label, select, input, textarea, [role="button"], [role="menuitem"]';
const TYPING = 'input:not([type="button"], [type="checkbox"], [type="radio"], [type="reset"], [type="submit"]), textarea';

function controlUnder(event) {
  // Keyboard activation reports no pointer position.
  if (event.detail === 0) return null;
  const rect = frame.getBoundingClientRect();
  const hit = frame.contentDocument?.elementFromPoint(
    event.clientX - rect.left - frame.clientLeft, event.clientY - rect.top - frame.clientTop);
  const control = hit?.closest(CONTROLS);
  return control && !control.disabled ? control : null;
}

activate.addEventListener('click', event => {
  setActive(true);
  frame.focus({ preventScroll: true });
  // Pass the click on, so a visitor who presses Print gets a print.
  const control = controlUnder(event);
  if (!control) return;
  control.focus({ preventScroll: true });
  if (control.matches('select')) {
    try { control.showPicker(); } catch {}
  } else if (!control.matches(TYPING)) {
    control.click();
  }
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
