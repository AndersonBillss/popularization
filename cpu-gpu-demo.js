const root = document.getElementById('cpu-gpu-demo');
if (root) {
  const TASK_COUNT = 48;
  const CPU_BATCH = 4;
  const GPU_BATCH = 24;
  const ACTIVE_MS = 340;
  const STEP_GAP_MS = 100;
  const cpuGrid = document.getElementById('cpu-task-grid');
  const gpuGrid = document.getElementById('gpu-task-grid');
  const cpuProgress = document.getElementById('cpu-progress');
  const gpuProgress = document.getElementById('gpu-progress');
  const cpuCount = document.getElementById('cpu-count');
  const gpuCount = document.getElementById('gpu-count');
  const runButton = document.getElementById('cpu-gpu-run');
  const resetButton = document.getElementById('cpu-gpu-reset');
  const status = document.getElementById('cpu-gpu-status');

  let cpuDone = 0;
  let gpuDone = 0;
  let running = false;
  let timer = null;

  function createTasks(grid) {
    const fragment = document.createDocumentFragment();
    for (let i = 0; i < TASK_COUNT; i++) {
      const task = document.createElement('span');
      task.className = 'cpu-gpu-task';
      task.dataset.state = 'queued';
      fragment.appendChild(task);
    }
    grid.replaceChildren(fragment);
  }

  function paintGrid(grid, completed, activeEnd = completed) {
    [...grid.children].forEach((task, i) => {
      task.dataset.state = i < completed ? 'complete' : i < activeEnd ? 'active' : 'queued';
    });
  }

  function paintPanel(grid, progress, count, completed, activeEnd = completed) {
    paintGrid(grid, completed, activeEnd);
    progress.setAttribute('aria-valuenow', String(completed));
    progress.firstElementChild.style.width = `${completed / TASK_COUNT * 100}%`;
    count.textContent = `${completed} / ${TASK_COUNT} complete`;
  }

  function paint() {
    paintPanel(cpuGrid, cpuProgress, cpuCount, cpuDone);
    paintPanel(gpuGrid, gpuProgress, gpuCount, gpuDone);
  }

  function reset() {
    window.clearTimeout(timer);
    timer = null;
    running = false;
    cpuDone = 0;
    gpuDone = 0;
    paint();
    runButton.disabled = false;
    runButton.textContent = 'Run comparison';
    resetButton.disabled = true;
    status.textContent = 'Ready to process 48 tasks.';
  }

  function processBatch() {
    if (!running) return;
    const cpuEnd = Math.min(TASK_COUNT, cpuDone + CPU_BATCH);
    const gpuEnd = Math.min(TASK_COUNT, gpuDone + GPU_BATCH);
    paintPanel(cpuGrid, cpuProgress, cpuCount, cpuDone, cpuEnd);
    paintPanel(gpuGrid, gpuProgress, gpuCount, gpuDone, gpuEnd);
    status.textContent = `Processing ${cpuEnd - cpuDone} CPU tasks and ${gpuEnd - gpuDone} GPU tasks.`;
    timer = window.setTimeout(() => {
      cpuDone = cpuEnd;
      gpuDone = gpuEnd;
      paint();
      if (cpuDone === TASK_COUNT && gpuDone === TASK_COUNT) {
        running = false;
        runButton.disabled = false;
        runButton.textContent = 'Run again';
        status.textContent = 'All tasks complete.';
        return;
      }
      timer = window.setTimeout(processBatch, STEP_GAP_MS);
    }, ACTIVE_MS);
  }

  createTasks(cpuGrid);
  createTasks(gpuGrid);
  paint();

  runButton.addEventListener('click', () => {
    if (running) return;
    if (cpuDone === TASK_COUNT && gpuDone === TASK_COUNT) reset();
    running = true;
    runButton.disabled = true;
    resetButton.disabled = false;
    processBatch();
  });
  resetButton.addEventListener('click', reset);
}
