(() => {
  "use strict";
  const data = window.ROMI_PROJECT || {};
  const practice = data.practice || [];
  const urls = {official: data.official?.url, run1: practice[0], run2: practice[1], run3: practice[2]};
  for (const a of document.querySelectorAll("[data-video]")) {
    const name = a.dataset.video;
    if (!urls[name]) continue;
    let url;
    try {
      url = new URL(urls[name], new URL("../", document.baseURI));
    } catch {
      continue;
    }
    if (!["https:", "http:", "file:"].includes(url.protocol)) continue;
    a.href = url.href;
    a.hidden = false;
    const label = document.querySelector(`[data-video-label="${name}"]`);
    if (label) label.hidden = true;
  }
})();
