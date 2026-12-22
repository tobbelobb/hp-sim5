import {
  createTapRecord,
  createViewController,
  resolveNavigationCursorZoomAnchor,
  resolveTouchNavigationCursorTapAction,
  shouldHideNavigationCursorOnClick,
} from '../../../hp-sim-3d/app/viewController.js';

describe('hp-sim navigation cursor interactions', () => {
  test('zoom reprojects the scene without clearing the world-space position trace', () => {
    const renderer = { setViewTransform: jest.fn(), clearPositionTrace: jest.fn(), requestRender: jest.fn() };
    const zoomInBtn = { addEventListener(name, fn) { this[name] = fn; }, toggleAttribute() {} };
    const controller = createViewController({
      document: { addEventListener() {} },
      window: { addEventListener() {} },
      world: { systems: [], getResource: () => renderer },
      dom: { zoomInBtn },
      state: { view: { scale: 1, offsetX: 0, offsetY: 0, offsetZ: 0 } },
      machines: { getMachines: () => [{}] },
      runtime: { isStageReady: () => true },
    });
    controller.bindUi();
    const now = jest.spyOn(performance, 'now').mockReturnValue(1000);
    zoomInBtn.click({ preventDefault() {} });
    now.mockReturnValue(1060);
    renderer.cameraMove();
    const halfway = renderer.setViewTransform.mock.lastCall[0].scaleMultiplier;
    zoomInBtn.click({ preventDefault() {} }); // Continues from where the zoom was going.
    now.mockReturnValue(2000);
    renderer.cameraMove();
    now.mockRestore();
    expect(halfway).toBeGreaterThan(1);
    expect(halfway).toBeLessThan(1.2);
    expect(renderer.setViewTransform.mock.lastCall[0].scaleMultiplier).toBeCloseTo(1.44);
    expect(renderer.cameraMove).toBeNull();
    expect(renderer.setViewTransform.mock.lastCall[0].scaleMultiplier).toBeGreaterThan(1);
    expect(renderer.clearPositionTrace).not.toHaveBeenCalled();
  });

  test.each(['modern', 'legacy'])('registers the mobile layout callback with the %s API', api => {
    const query = api === 'modern'
      ? { addEventListener: jest.fn(), addListener: jest.fn() }
      : { addListener: jest.fn() };
    const controller = createViewController({
      document: { addEventListener: jest.fn() },
      window: { addEventListener: jest.fn(), matchMedia: jest.fn().mockReturnValue(query) },
      dom: {},
      state: { view: { scale: 1 } },
      runtime: { isStageReady: () => false },
    });

    controller.bindUi();

    if (api === 'modern') {
      expect(query.addEventListener).toHaveBeenCalledWith('change', controller.handleLayoutChange);
      expect(query.addListener).not.toHaveBeenCalled();
    } else {
      expect(query.addListener).toHaveBeenCalledWith(controller.handleLayoutChange);
    }
  });

  test('keeps wheel zoom centered on the nav cursor when it is active', () => {
    const anchor = { x: 180, y: 240 };

    expect(resolveNavigationCursorZoomAnchor(anchor, false)).toBe(anchor);
    expect(resolveNavigationCursorZoomAnchor(anchor, true)).toBe(null);
  });

  test('turns a double tap into focus and the next tap into hide', () => {
    const firstTap = createTapRecord(180, 240, 1000);
    const focusAction = resolveTouchNavigationCursorTapAction({
      navigationCursorActive: false,
      lastCanvasTap: firstTap,
      lastNavigationCursorTap: null,
      clientX: 184,
      clientY: 236,
      nowMs: 1200,
      movementPx: 3,
      durationMs: 80,
      maxDelayMs: 320,
      maxDistancePx: 24,
      maxMovementPx: 18,
      maxDurationMs: 280,
    });

    expect(focusAction).toBe('focus');

    const hideAction = resolveTouchNavigationCursorTapAction({
      navigationCursorActive: true,
      lastCanvasTap: null,
      lastNavigationCursorTap: createTapRecord(184, 236, 1200),
      clientX: 186,
      clientY: 238,
      nowMs: 1360,
      movementPx: 2,
      durationMs: 70,
      maxDelayMs: 320,
      maxDistancePx: 24,
      maxMovementPx: 18,
      maxDurationMs: 280,
    });

    expect(hideAction).toBe('hide');
  });

  test('ignores long or dragged taps for nav cursor gestures', () => {
    expect(resolveTouchNavigationCursorTapAction({
      navigationCursorActive: false,
      lastCanvasTap: null,
      lastNavigationCursorTap: null,
      clientX: 180,
      clientY: 240,
      nowMs: 1000,
      movementPx: 20,
      durationMs: 80,
      maxDelayMs: 320,
      maxDistancePx: 24,
      maxMovementPx: 18,
      maxDurationMs: 280,
    })).toBe('ignore');

    expect(resolveTouchNavigationCursorTapAction({
      navigationCursorActive: false,
      lastCanvasTap: null,
      lastNavigationCursorTap: null,
      clientX: 180,
      clientY: 240,
      nowMs: 1000,
      movementPx: 3,
      durationMs: 400,
      maxDelayMs: 320,
      maxDistancePx: 24,
      maxMovementPx: 18,
      maxDurationMs: 280,
    })).toBe('ignore');
  });

  test('uses triple click detail to hide the active nav cursor', () => {
    expect(shouldHideNavigationCursorOnClick({ navigationCursorActive: true, clickDetail: 3 })).toBe(true);
    expect(shouldHideNavigationCursorOnClick({ navigationCursorActive: true, clickDetail: 2 })).toBe(false);
    expect(shouldHideNavigationCursorOnClick({ navigationCursorActive: false, clickDetail: 3 })).toBe(false);
  });
});

test('browser modifiers leave shortcuts and their default actions alone', () => {
  const document = { addEventListener(name, fn) { this[name] = fn; } };
  const resetBtn = { click: jest.fn() };
  createViewController({
    document, window: { addEventListener() {} }, dom: { resetBtn },
    state: { view: { scale: 1 } }, runtime: { isStageReady: () => false },
  }).bindUi();
  const event = { key: 'r', preventDefault: jest.fn() };
  for (const modifier of ['ctrlKey', 'metaKey', 'altKey']) {
    document.keydown({ ...event, [modifier]: true });
  }
  expect(resetBtn.click).not.toHaveBeenCalled();
  expect(event.preventDefault).not.toHaveBeenCalled();
  document.keydown(event);
  expect(resetBtn.click).toHaveBeenCalledTimes(1);
  expect(event.preventDefault).toHaveBeenCalledTimes(1);
});
