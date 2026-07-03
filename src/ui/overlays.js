// HUD overlays + toast. Internal DOM bindings target the `hud-*` IDs from
// index.html. main.js's English toast strings pass through unchanged —
// those ARE the older professional labels the user wants.

export function makeOverlays() {
  const loading = document.getElementById('hud-loading');
  const collision = document.getElementById('hud-collision');
  const toast = document.getElementById('hud-toast');
  let toastTimer = null;

  return {
    showLoading() {
      loading.classList.remove('is-hidden');
      // Static text in the HTML ("Calculating path…") stays as-is.
    },
    hideLoading() {
      loading.classList.add('is-hidden');
    },
    // Defaults preserve the old contact-collision message; the runtime proximity
    // monitor passes its own ("Emergency stop" + the clearance) for a sub-contact halt.
    showCollision(title = 'Collision!', msg = 'The vehicle struck an obstacle or boundary.') {
      const t = document.getElementById('hud-collision-title');
      const m = document.getElementById('hud-collision-msg');
      if (t) t.textContent = title;
      if (m) m.textContent = msg;
      collision.classList.remove('is-hidden');
    },
    hideCollision() {
      collision.classList.add('is-hidden');
    },
    showToast(msg, ms = 1800) {
      toast.textContent = msg;
      toast.classList.remove('is-hidden');
      if (toastTimer) clearTimeout(toastTimer);
      toastTimer = setTimeout(() => toast.classList.add('is-hidden'), ms);
    },
    onCollisionReset(cb) {
      document.getElementById('hud-collision-clear').addEventListener('click', cb);
    },
  };
}
