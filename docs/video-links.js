// WHEELSON: use the four MP4s at the root of main, even with an older project-data.js.
(() => {
  "use strict";

  const raw = "https://raw.githubusercontent.com/L0G007/ME-4305-ROMI/main/";
  const github = "https://github.com/L0G007/ME-4305-ROMI/blob/main/";
  const runs = [
    ["official-run", "official", "WHEELSON_OfficialRUN.mp4"],
    ["practice-run-1", "run1", "WHEELSON_1.mp4"],
    ["practice-run-2", "run2", "WHEELSON_2.mp4"],
    ["practice-run-3", "run3", "WHEELSON_3.mp4"]
  ];
  const players = document.querySelectorAll(".recording video");

  // Keep even an older copy with an audio track silent inside the portfolio.
  for (const player of players) {
    player.defaultMuted = true;
    player.muted = true;
    player.addEventListener("volumechange", () => {
      if (!player.muted) player.muted = true;
    });
    player.addEventListener("play", () => {
      player.muted = true;
      for (const other of players) if (other !== player) other.pause();
    });
    const help = player.closest(".recording").querySelector(".media-help");
    if (help) {
      // Capture errors from either the video or its nested source element.
      player.addEventListener("error", () => { help.hidden = false; }, true);
      player.addEventListener("playing", () => { help.hidden = true; });
    }
  }

  function refreshVideos() {
    // New URL per page visit; keep it stable during playback and seeking.
    const version = "?v=" + Date.now();
    for (const [id, key, file] of runs) {
      const url = raw + file + version;
      const card = document.getElementById(id);
      if (card) {
        const player = card.querySelector("video");
        if (player) {
          player.muted = true;
          player.preload = "none";
          const source = player.querySelector("source");
          if (source) {
            player.removeAttribute("src");
            source.src = url;
          } else {
            player.src = url;
          }
          player.load();
        }
        const links = card.querySelectorAll(".recording-links a");
        if (links[0]) links[0].href = url;
        if (links[1]) links[1].href = github + file;
      }

      // Older evidence pages used text links instead of embedded players.
      const legacy = document.querySelector('[data-video="' + key + '"]');
      if (legacy) {
        legacy.href = url;
        legacy.hidden = false;
        const label = document.querySelector('[data-video-label="' + key + '"]');
        if (label) label.hidden = true;
      }
    }
  }

  refreshVideos();
  window.addEventListener("pageshow", event => {
    if (event.persisted) refreshVideos();
  });
})();
