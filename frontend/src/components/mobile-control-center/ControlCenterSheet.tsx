'use client';

import { ReactNode, useEffect } from 'react';
import {
  motion,
  useMotionValue,
  useDragControls,
  useTransform,
  animate,
  AnimatePresence,
} from 'framer-motion';

interface ControlCenterSheetProps {
  open: boolean;
  onClose: () => void;
  children: ReactNode;
}

export default function ControlCenterSheet({
  open,
  onClose,
  children,
}: ControlCenterSheetProps) {
  const dragControls = useDragControls();
  const y = useMotionValue(0);
  const backdropOpacity = useTransform(y, [0, 400], [1, 0]);

  useEffect(() => {
    if (open) {
      const controls = animate(y, 0, {
        type: 'spring',
        damping: 34,
        stiffness: 340,
      });
      return () => controls.stop();
    }
  }, [open, y]);

  useEffect(() => {
    if (!open) return;
    const handleEscape = (event: KeyboardEvent) => {
      if (event.key === 'Escape') onClose();
    };
    document.addEventListener('keydown', handleEscape);
    return () => document.removeEventListener('keydown', handleEscape);
  }, [open, onClose]);

  useEffect(() => {
    if (open) {
      const prev = document.body.style.overflow;
      document.body.style.overflow = 'hidden';
      return () => {
        document.body.style.overflow = prev;
      };
    }
  }, [open]);

  return (
    <AnimatePresence>
      {open && (
        <>
          <motion.div
            initial={{ opacity: 0 }}
            animate={{ opacity: 1, transition: { duration: 0.2 } }}
            exit={{ opacity: 0, transition: { duration: 0.2 } }}
            style={{ opacity: backdropOpacity }}
            onClick={onClose}
            role="button"
            aria-label="Close control center"
            tabIndex={-1}
            className="fixed inset-0 z-[95] bg-black/50 backdrop-blur-sm"
          />

          <motion.div
            drag="y"
            dragListener={false}
            dragControls={dragControls}
            dragMomentum={false}
            dragConstraints={{ top: 0, bottom: 0 }}
            dragElastic={{ top: 0, bottom: 0.6 }}
            initial={{ y: '100%' }}
            animate={{ y: 0 }}
            exit={{ y: '100%', transition: { type: 'spring', damping: 38, stiffness: 360 } }}
            transition={{ type: 'spring', damping: 34, stiffness: 340 }}
            onDrag={() => {
              const v = y.get();
              if (v < 0) y.set(0);
            }}
            onDragEnd={(_, info) => {
              const vel = info.velocity.y;
              const offset = info.offset.y;
              if (vel > 500 || offset > 160) {
                onClose();
              } else {
                animate(y, 0, { type: 'spring', damping: 34, stiffness: 340 });
              }
            }}
            style={{ y }}
            className="fixed left-0 right-0 bottom-0 z-[100] flex flex-col
              max-h-[90vh]
              rounded-t-[28px] overflow-hidden isolate
              shadow-[0_-24px_60px_-12px_rgba(130,29,183,0.35),0_-4px_24px_rgba(0,0,0,0.3)]
              pb-[env(safe-area-inset-bottom)]"
          >
            {/* Glass base */}
            <div
              aria-hidden
              className="absolute inset-0 -z-20
                bg-white/85 dark:bg-[linear-gradient(180deg,rgba(138,43,226,0.22)_0%,rgba(45,26,69,0.88)_35%,rgba(15,9,25,0.96)_100%)]
                backdrop-blur-2xl backdrop-saturate-150"
            />
            {/* Purple glow orb - upper left (dark mode) */}
            <div
              aria-hidden
              className="pointer-events-none absolute -z-10 -top-24 -left-16 w-64 h-64 rounded-full
                bg-[radial-gradient(circle,rgba(186,85,255,0.15)_0%,transparent_70%)]
                dark:bg-[radial-gradient(circle,rgba(186,85,255,0.45)_0%,transparent_70%)]
                blur-2xl"
            />
            {/* Top highlight edge */}
            <div
              aria-hidden
              className="pointer-events-none absolute inset-x-0 top-0 h-px
                bg-gradient-to-r from-transparent via-black/10 dark:via-white/40 to-transparent"
            />
            {/* Inner border */}
            <div
              aria-hidden
              className="pointer-events-none absolute inset-0 rounded-t-[28px] border-t border-gray-200 dark:border-white/15"
            />

            {/* Drag handle */}
            <div
              onPointerDown={(e) => dragControls.start(e)}
              className="flex-shrink-0 select-none cursor-grab active:cursor-grabbing pt-2.5 pb-2"
              style={{ touchAction: 'none' }}
            >
              <div className="mx-auto w-11 h-[5px] rounded-full bg-gray-300 dark:bg-white/40 shadow-[0_0_6px_rgba(0,0,0,0.08)]" />
            </div>

            {/* Scrollable content */}
            <div
              className="flex-1 overflow-y-auto overscroll-contain px-4 pb-4 pt-1"
              style={{ touchAction: 'pan-y' }}
            >
              {children}
            </div>
          </motion.div>
        </>
      )}
    </AnimatePresence>
  );
}
