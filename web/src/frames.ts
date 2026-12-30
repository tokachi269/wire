/** Lets the page draw and take input before work that is spread over frames goes on. */
export function framePassed(): Promise<void> {
  // A frame callback does not come while the page is hidden, and the work should go on there.
  return new Promise((resolve) => setTimeout(resolve, 0));
}
