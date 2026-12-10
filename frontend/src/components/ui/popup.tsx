'use client';

import React from 'react';
import Container from './container';
import { X } from 'lucide-react';
import { MenuActionType } from '../../types/RobotActionTypes';

interface PopupProps {
  isOpen: boolean;
  title?: string | React.ReactNode;
  actions?: MenuActionType[];
  onClose: () => void;
  children?: React.ReactNode;
  className?: string;
  customContentClasses?: string;
  /** Stacking class for the backdrop; raise it to open above other modals. */
  zIndexClassName?: string;
}

export default function Popup({
  isOpen,
  title = '',
  actions,
  onClose,
  children,
  className = '',
  customContentClasses = '',
  zIndexClassName = 'z-50',
}: PopupProps) {
  if (!isOpen) return null;

  return (
    <div className={`fixed inset-0 ${zIndexClassName} flex items-center justify-center overflow-y-auto bg-black bg-opacity-50 p-4`}>
      {/* w-full lets caller widths like `w-full max-w-md` resolve against the
          padded viewport, so modals keep a margin on small screens. my-auto
          centers when the modal fits and top-aligns (scrollable) when it is
          taller than the viewport. The close button positions against
          Container's own `relative` root, not this. */}
      <div className="relative w-full my-auto flex items-center justify-center">
        <Container
          title={title}
          actions={actions}
          className={className}
          customContentClasses={customContentClasses}
        >
          <button
            onClick={onClose}
            className="absolute top-2 right-2 p-2 hover:bg-gray-300 rounded-full"
          >
            <X className="w-5 h-5" />
          </button>
          {children}
        </Container>
      </div>
    </div>
  );
}
