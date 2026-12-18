(function () {
  "use strict";

  const project = window.ROMI_PROJECT || {};
  function secureUrl(value) {
    try {
      const url = new URL(value);
      return url.protocol === "https:" ? url.href : "";
    } catch {
      return "";
    }
  }

  const repository = secureUrl(project.repositoryUrl);
  if (repository) {
    document.querySelectorAll("[data-repo]").forEach(link => { link.href = repository; });
  }

  const official = project.official || {};
  const practice = project.practice || [];
  const videos = {
    official: official.url,
    run1: practice[0],
    run2: practice[1],
    run3: practice[2],
  };

  for (const link of document.querySelectorAll("[data-video]")) {
    const key = link.dataset.video;
    const url = secureUrl(videos[key]);
    if (!url) continue;
    link.href = url;
    link.hidden = false;
    if (key === "official") document.querySelector('[data-missing="official"]').hidden = true;
  }

  if (official.outcome) document.getElementById("official-outcome").textContent = official.outcome;
}());
