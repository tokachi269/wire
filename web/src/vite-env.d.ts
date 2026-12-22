/// <reference types="vite/client" />
declare module "*App.svelte" {
  const app: import("svelte").Component<{
    actions: import("./actions/viewer").ViewerActions;
    store: import("./store/viewer").ViewerStore;
    mountScene: (host: HTMLElement) => void;
  }>;
  export default app;
}

