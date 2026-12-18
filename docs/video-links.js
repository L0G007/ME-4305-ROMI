// Leave standard video controls and both file links available without JavaScript.
(() => {
  "use strict";
  const players = document.querySelectorAll(".recording video");
  for (const player of players) {
    player.addEventListener("play", () => {
      for (const other of players) if (other !== player) other.pause();
    });
    const help = player.parentElement.querySelector(".media-help");
    const onError = () => { help.hidden = false; };
    player.addEventListener("error", onError);
    player.querySelector("source").addEventListener("error", onError);
    player.addEventListener("playing", () => { help.hidden = true; });
  }
  // Also support a cached copy of the earlier evidence page.
  const data = window.ROMI_PROJECT;
  if (!data) return;
  const urls = {official: data.official.url, run1: data.practice[0],
                run2: data.practice[1], run3: data.practice[2]};
  for (const link of document.querySelectorAll("[data-video]")) {
    const key = link.dataset.video;
    if (!urls[key]) continue;
    link.href = urls[key];
    link.hidden = false;
    const label = document.querySelector('[data-video-label="' + key + '"]');
    if (label) label.hidden = true;
  }
})();
