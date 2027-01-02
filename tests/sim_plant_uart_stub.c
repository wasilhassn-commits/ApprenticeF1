/* Fallback for sim plants that ignore UART input; a plant's own version wins. */
__attribute__((weak)) void Plant_OnUartRx(const char* line) { (void)line; }
