const systemDark = matchMedia('(prefers-color-scheme: dark)');
const themeKey = 'hangprinter.org.theme';
const themeButton = document.createElement('button');
themeButton.type = 'button';
themeButton.className = 'theme-toggle';
themeButton.innerHTML = `<svg viewBox="0 0 24 24" width="19" height="19" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">
  <path class="moon" d="M20.7 14A9 9 0 0 1 10 3.3 9 9 0 1 0 20.7 14Z"/>
  <g class="sun"><circle cx="12" cy="12" r="4"/><path d="M12 2v2m0 16v2M2 12h2m16 0h2M5 5l1.5 1.5m11 11L19 19M5 19l1.5-1.5m11-11L19 5"/></g>
</svg>`;
document.querySelector('.masthead nav').after(themeButton);

let preference;
try {
  preference = localStorage.getItem(themeKey);
} catch {
  // Follow the system when storage is unavailable.
}

function applyTheme() {
  const dark = preference ? preference === 'dark' : systemDark.matches;
  document.documentElement.dataset.theme = dark ? 'dark' : 'light';
  themeButton.title = dark ? 'Switch to light mode' : 'Switch to dark mode';
  themeButton.setAttribute('aria-label', themeButton.title);
  const simulator = document.querySelector('iframe[data-site-theme]');
  if (simulator) simulator.dataset.siteTheme = dark ? 'graphite' : 'hangprinter';
}

applyTheme();
systemDark.addEventListener('change', applyTheme);
themeButton.addEventListener('click', () => {
  preference = document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark';
  applyTheme();
  try {
    localStorage.setItem(themeKey, preference);
  } catch {
    // The choice still works for this page.
  }
});

let burger = document.querySelector(".burger")
let mobileMenu = document.querySelector("#mobile-menu")
let blurOverlay = document.querySelector(".blur-overlay")

let menuIsClosed = true

burger?.addEventListener("click", async () => {

    if (menuIsClosed) {
        mobileMenu.style.display = "flex"
        blurOverlay.style.display = "block"
        burger.style.transform = "rotate(90deg)"

        const openMenu = mobileMenu.animate(
            { transform: "translateY(650px)" },
            { duration: 600, easing: "ease-in-out", fill: "forwards" }
        );
        await openMenu.finished;
        openMenu.commitStyles()
        openMenu.cancel();

        menuIsClosed = false
    }
    else {
        blurOverlay.style.display = "none"
        burger.style.transform = "rotate(0)"

        const closeMenu = mobileMenu.animate(
            { transform: "translateY(0px)" },
            { duration: 600, easing: "ease-in-out", fill: "forwards" }
        );
        await closeMenu.finished;
        closeMenu.commitStyles()
        closeMenu.cancel();

        menuIsClosed = true
    }


})


blurOverlay?.addEventListener("click", async () => {
    if (menuIsClosed == false) {
        // mobileMenu.style.display = "none"
        blurOverlay.style.display = "none"
        burger.style.transform = "rotate(0)"

        const closeMenu = mobileMenu.animate(
            { transform: "translateY(0px)" },
            { duration: 600, easing: "ease-in-out", fill: "forwards" }
        );
        await closeMenu.finished;
        closeMenu.commitStyles()
        closeMenu.cancel();

        menuIsClosed = true
    }
})
