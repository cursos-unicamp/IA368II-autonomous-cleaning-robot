import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

// base './' para poder servirlo desde una subcarpeta (Vercel /panel/) o desde el backend (/)
export default defineConfig({ plugins: [react()], base: './', server: { port: 5173 } });
