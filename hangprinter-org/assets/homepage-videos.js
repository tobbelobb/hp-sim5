import './homepage-videos.css';

const everyday = document.getElementById('intro');
const introPlay = document.querySelector('.intro-play');
const films = [...document.querySelectorAll('.simulation-film video')];
const recovery = document.getElementById('videoRecovery');
const status = recovery.querySelector('[role="status"]');
const retry = recovery.querySelector('button');

const source = everyday.src;
let download = null;
let resumeAt = 0;
let rate = 1;
let wantsPlayback = false;
let waitingTimer;

function pauseFilms(except) {
  for (const film of films) {
    if (film !== except) film.pause();
  }
}

function offerRetry() {
  download = null;
  recovery.hidden = false;
  status.textContent = 'Video interrupted.';
  retry.textContent = 'Retry';
}

// GitLab Pages returns the whole MP4 even for a byte range. After a network
// error, download one complete copy so the browser can seek locally.
function recoverVideo() {
  if (download) return;
  const request = new XMLHttpRequest();
  download = request;
  recovery.hidden = false;
  status.textContent = 'Reconnecting…';
  retry.textContent = 'Cancel';
  request.open('GET', source);
  request.responseType = 'blob';
  let idleTimer;
  const resetTimeout = () => {
    clearTimeout(idleTimer);
    idleTimer = setTimeout(() => request.abort(), 30_000);
  };
  request.onloadend = () => clearTimeout(idleTimer);
  request.onprogress = ({ lengthComputable, loaded, total }) => {
    resetTimeout();
    if (lengthComputable) status.textContent = `Reloading video · ${Math.floor(100 * loaded / total)}%`;
  };
  request.onabort = request.onerror = offerRetry;
  request.onload = () => {
    if (request.status !== 200 || !request.response.size || request.response.type === 'text/html') {
      offerRetry();
      return;
    }
    download = null;
    recovery.hidden = true;
    everyday.src = URL.createObjectURL(request.response);
    everyday.addEventListener('loadedmetadata', () => {
      everyday.currentTime = resumeAt;
      everyday.playbackRate = rate;
      if (wantsPlayback && films.every(film => film.paused)) everyday.play().catch(() => {});
    }, { once: true });
    everyday.load();
  };
  resetTimeout();
  request.send();
}

function interruptStream() {
  if (everyday.src !== source) return;
  clearTimeout(waitingTimer);
  resumeAt = everyday.currentTime;
  rate = everyday.playbackRate;
  // Stop native retries before starting a separate download.
  everyday.removeAttribute('src');
  everyday.load();
  if (wantsPlayback && films.every(film => film.paused)) recoverVideo();
  else offerRetry();
}

// A dropped connection can leave the player buffering without ever firing error.
// Allow slow connections to continue while they are receiving data.
function watchBuffering() {
  clearTimeout(waitingTimer);
  const buffering = () => !everyday.paused && everyday.readyState < everyday.HAVE_FUTURE_DATA;
  if (everyday.src === source && buffering()) {
    waitingTimer = setTimeout(() => {
      if (buffering()) interruptStream();
    }, 8000);
  }
}
everyday.addEventListener('waiting', watchBuffering);
everyday.addEventListener('progress', watchBuffering);
everyday.addEventListener('playing', () => clearTimeout(waitingTimer));
everyday.addEventListener('error', () => {
  // A failure before metadata arrives can also look like an unsupported source.
  const code = everyday.error?.code;
  const startupFailed = code === MediaError.MEDIA_ERR_SRC_NOT_SUPPORTED && everyday.canPlayType('video/mp4');
  if (code === MediaError.MEDIA_ERR_NETWORK || startupFailed) interruptStream();
});
retry.addEventListener('click', () => {
  if (download) {
    download.abort();
  } else {
    wantsPlayback = true;
    pauseFilms();
    recoverVideo();
  }
});
everyday.addEventListener('playing', () => everyday.classList.add('started'), { once: true });
everyday.addEventListener('play', () => {
  wantsPlayback = true;
  pauseFilms();
});
everyday.addEventListener('pause', () => {
  clearTimeout(waitingTimer);
  if (everyday.src === source && !everyday.error) wantsPlayback = false;
});

for (const film of films) {
  const playButton = film.closest('.simulation-film').querySelector('.film-play');
  playButton.hidden = false;
  playButton.addEventListener('click', () => film.play());
  film.addEventListener('click', event => {
    event.preventDefault();
    if (film.paused) film.play();
    else film.pause();
  });
  film.addEventListener('play', () => {
    wantsPlayback = false;
    download?.abort();
    everyday.pause();
    pauseFilms(film);
    playButton.hidden = true;
  });
  film.addEventListener('pause', () => { playButton.hidden = false; });
}
// Leave the poster up until the visitor starts the film. Without JS the
// native controls are available from the start.
everyday.controls = false;
introPlay.hidden = false;
introPlay.addEventListener('click', () => {
  introPlay.hidden = true;
  everyday.controls = true;
  everyday.focus({ preventScroll: true });
  everyday.play().catch(() => {}); // Native controls and network recovery remain available.
});

// Keep the eight looping demonstrations off the network until they approach the viewport.
const clips = document.querySelectorAll('video[loop]');
if ('IntersectionObserver' in window) {
  const observer = new IntersectionObserver(entries => {
    for (const { target, isIntersecting } of entries) {
      if (isIntersecting) target.play().catch(() => {});
      else target.pause();
    }
  }, { rootMargin: '150px 0px' });
  clips.forEach(clip => observer.observe(clip));
} else {
  clips.forEach(clip => { clip.autoplay = true; });
}
