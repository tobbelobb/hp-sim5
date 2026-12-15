const MOBILE_MACHINES_MENU_MARGIN_PX = 12;
const MACHINE_MENU_HOVER_CLOSE_DELAY_MS = 3000;

export function createMachineMenuController({
  document,
  window,
  dom,
  isMobileLayout = () => false,
} = {}) {
  let isOpen = false;
  let hoverCloseTimeout = null;
  let hoverTrackingEnabled = false;
  let pointerInside = false;
  let focusInside = false;

  const isInsideMenu = (node) => node instanceof Node && (dom.machinesMenu?.contains(node) || dom.machinesToggle?.contains(node));

  function clearInlinePosition() {
    if (!dom.machinesMenu) return;
    dom.machinesMenu.style.left = '';
    dom.machinesMenu.style.right = '';
    dom.machinesMenu.style.transform = '';
  }

  function syncPlacement() {
    if (!isOpen || !isMobileLayout() || !dom.machinesMenu || !dom.machinesToggle) {
      if (!isMobileLayout() || isOpen) clearInlinePosition();
      return;
    }
    const parentRect = (dom.machinesContainer ?? dom.machinesMenu.parentElement)?.getBoundingClientRect();
    const toggleRect = dom.machinesToggle.getBoundingClientRect();
    const menuRect = dom.machinesMenu.getBoundingClientRect();
    const viewportWidth = window.innerWidth || document.documentElement.clientWidth || 0;
    if (!parentRect || !menuRect || viewportWidth <= 0) return;
    const maxLeft = Math.max(MOBILE_MACHINES_MENU_MARGIN_PX, viewportWidth - menuRect.width - MOBILE_MACHINES_MENU_MARGIN_PX);
    const targetLeft = Math.max(MOBILE_MACHINES_MENU_MARGIN_PX, Math.min(toggleRect.left + toggleRect.width / 2 - menuRect.width / 2, maxLeft));
    dom.machinesMenu.style.left = `${targetLeft - (parentRect.left || 0)}px`;
    dom.machinesMenu.style.right = 'auto';
    dom.machinesMenu.style.transform = 'none';
  }

  function isHoverCapableDesktop() {
    try {
      return window.matchMedia ? window.matchMedia('(hover: hover) and (pointer: fine)').matches : !isMobileLayout();
    } catch {
      return !isMobileLayout();
    }
  }

  function clearHoverTimeout() {
    if (hoverCloseTimeout !== null) {
      window.clearTimeout(hoverCloseTimeout);
      hoverCloseTimeout = null;
    }
  }

  function scheduleHoverClose() {
    if (!hoverTrackingEnabled) return;
    clearHoverTimeout();
    hoverCloseTimeout = window.setTimeout(() => {
      hoverCloseTimeout = null;
      if (!hoverTrackingEnabled || !isOpen || pointerInside || focusInside) return;
      if (dom.machinesMenu?.contains(document.activeElement)) {
        focusInside = true;
        return;
      }
      close();
    }, MACHINE_MENU_HOVER_CLOSE_DELAY_MS);
  }

  function handleOutsideInteraction(event) {
    if (isOpen && event.target instanceof Node && !isInsideMenu(event.target)) close();
  }

  function handleKeydown(event) {
    if (isOpen && (event.key === 'Escape' || event.key === 'Esc')) {
      event.preventDefault();
      close({ focusToggle: true });
    }
  }

  function setOutsideListeners(attach) {
    const method = attach ? 'addEventListener' : 'removeEventListener';
    for (const evt of ['mousedown', 'touchstart', 'click']) document[method](evt, handleOutsideInteraction, true);
    document[method]('keydown', handleKeydown, true);
  }

  function open() {
    if (!dom.machinesMenu || !dom.machinesToggle || isOpen) return;
    isOpen = true;
    dom.machinesMenu.classList.remove('sim-hidden');
    dom.machinesToggle.setAttribute('aria-expanded', 'true');
    dom.machinesContainer?.setAttribute('data-open', 'true');
    (window.requestAnimationFrame ?? ((fn) => window.setTimeout(fn, 0)))(() => syncPlacement());
    dom.machinesMenu.querySelector('input, button')?.focus?.({ preventScroll: true });
    setOutsideListeners(true);
    hoverTrackingEnabled = Boolean(dom.machinesContainer) && isHoverCapableDesktop();
    clearHoverTimeout();
    if (hoverTrackingEnabled) {
      pointerInside = [dom.machinesMenu, dom.machinesToggle].some((el) => el instanceof HTMLElement && el.matches(':hover'));
      if (!pointerInside && !focusInside) scheduleHoverClose();
    }
  }

  function close({ focusToggle = false } = {}) {
    if (!dom.machinesMenu || !dom.machinesToggle || !isOpen) return;
    isOpen = false;
    dom.machinesMenu.classList.add('sim-hidden');
    dom.machinesToggle.setAttribute('aria-expanded', 'false');
    dom.machinesContainer?.setAttribute('data-open', 'false');
    clearInlinePosition();
    setOutsideListeners(false);
    hoverTrackingEnabled = false;
    pointerInside = false;
    focusInside = false;
    clearHoverTimeout();
    if (focusToggle) dom.machinesToggle.focus({ preventScroll: true });
  }

  function bindHoverFocus(element, checkRelatedTarget) {
    if (!element) return;
    element.addEventListener('mouseenter', () => { pointerInside = true; clearHoverTimeout(); });
    element.addEventListener('mouseleave', (event) => {
      if (!hoverTrackingEnabled || (checkRelatedTarget && isInsideMenu(event?.relatedTarget))) return;
      pointerInside = false;
      scheduleHoverClose();
    });
    element.addEventListener('focusin', () => { focusInside = true; clearHoverTimeout(); });
    element.addEventListener('focusout', (event) => {
      if (checkRelatedTarget && isInsideMenu(event?.relatedTarget)) return;
      focusInside = false;
      if (hoverTrackingEnabled) scheduleHoverClose();
    });
  }

  function bindUi() {
    if (dom.machinesMenu) {
      dom.machinesMenu.setAttribute('tabindex', '-1');
      bindHoverFocus(dom.machinesMenu, true);
    }
    if (dom.machinesToggle) {
      dom.machinesToggle.addEventListener('click', (event) => {
        event.preventDefault();
        if (isOpen) close();
        else open();
      });
      bindHoverFocus(dom.machinesToggle, false);
    }
  }

  return { bindUi, open, close, syncPlacement };
}
