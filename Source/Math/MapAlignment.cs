using UnityEngine;

namespace QingLan
{
    // KSP's map switches from 3D lines to a screen-space VectorCanvas when
    // zoomed out. The canvas can keep its old centre and projection on resize.
    [KSPAddon(KSPAddon.Startup.Flight,false)]
    public sealed class MapAlignment : MonoBehaviour
    {
        void LateUpdate()
        {
            if(!HighLogic.LoadedSceneIsFlight || MapView.fetch==null)return;
            Camera camera=MapView.fetch.VectorCamera;
            if(camera==null || !camera.orthographic || camera.targetTexture!=null)return;
            RectTransform canvas=camera.transform.parent as RectTransform;
            if(canvas==null || canvas.name!="VectorCanvas" || canvas.parent!=null)return;
            int width=Screen.width,height=Screen.height;
            Rect viewport=camera.rect;
            if(width<=0 || height<=0 || viewport.x!=0 || viewport.y!=0 ||
                viewport.width!=1 || viewport.height!=1)return;

            // Set the canvas origin as well as the lens. Moving the camera alone
            // introduces another offset when Unity rescales its parent.
            float halfW=width*.5f,halfH=height*.5f;
            Vector3 centre=canvas.position;
            if(Mathf.Abs(camera.orthographicSize-halfH)>.01f)
                camera.orthographicSize=halfH;
            if(Mathf.Abs(centre.x-halfW)>.01f || Mathf.Abs(centre.y-halfH)>.01f)
                canvas.position=new Vector3(halfW,halfH,centre.z);
        }
    }
}
